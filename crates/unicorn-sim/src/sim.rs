//! Multi-agent simulator (`f110_gym/envs/base_classes.py`).

use crate::collision;
use crate::dynamics::{integrate, pid, Integrator, State, VehicleParams};
use crate::laser::{check_ttc, ray_cast_agent, BeamTable, ScanSimulator};
use crate::map::GridMap;
use rand::SeedableRng;
use rand_chacha::ChaCha8Rng;
use rand_distr::{Distribution, Normal};
use std::collections::VecDeque;
use std::f64::consts::TAU;
use std::sync::Arc;

const STEER_BUFFER_SIZE: usize = 2;
const TTC_THRESH: f64 = 0.005;
const LASER_DISTANCE: f64 = 0.27;

#[derive(Debug, Clone)]
pub struct SimulatorConfig {
    pub params: VehicleParams,
    pub num_agents: usize,
    pub seed: u64,
    pub time_step: f64,
    pub integrator: Integrator,
    pub num_beams: usize,
    pub fov: f64,
    /// Standard deviation of per-beam Gaussian noise; `0.0` gives a deterministic scan.
    pub scan_noise_std: f64,
}

impl Default for SimulatorConfig {
    fn default() -> Self {
        Self {
            params: VehicleParams::default(),
            num_agents: 1,
            seed: 12345,
            time_step: 0.01,
            integrator: Integrator::Rk4,
            num_beams: 1080,
            fov: 4.7,
            scan_noise_std: 0.01,
        }
    }
}

#[derive(Debug, Clone)]
pub struct Agent {
    /// `[x, y, steer, v, yaw, yaw_rate, slip]`
    pub state: State,
    pub in_collision: bool,
    steer_buffer: VecDeque<f64>,
    rng: ChaCha8Rng,
}

impl Agent {
    pub fn pose(&self) -> [f64; 3] {
        [self.state[0], self.state[1], self.state[4]]
    }
}

/// Result of a [`Simulator::step`]. Buffers are reused between steps.
#[derive(Debug, Clone, Default)]
pub struct Observation {
    pub scans: Vec<Vec<f64>>,
    pub collisions: Vec<bool>,
    pub collision_idx: Vec<i32>,
}

pub struct Simulator {
    pub cfg: SimulatorConfig,
    pub agents: Vec<Agent>,
    pub map: Arc<GridMap>,
    scanner: ScanSimulator,
    beams: BeamTable,
    obs: Observation,
    noise: Option<Normal<f64>>,
}

impl Simulator {
    pub fn new(cfg: SimulatorConfig, map: Arc<GridMap>) -> Self {
        let p = &cfg.params;
        let beams = BeamTable::new(cfg.num_beams, cfg.fov, p.width, p.lf, p.lr);
        let scanner = ScanSimulator::new(cfg.num_beams, cfg.fov);
        let agents = (0..cfg.num_agents)
            .map(|i| Agent {
                state: [0.0; 7],
                in_collision: false,
                steer_buffer: VecDeque::with_capacity(STEER_BUFFER_SIZE + 1),
                rng: ChaCha8Rng::seed_from_u64(cfg.seed.wrapping_add(i as u64)),
            })
            .collect();
        let noise = (cfg.scan_noise_std > 0.0)
            .then(|| Normal::new(0.0, cfg.scan_noise_std).expect("finite, positive noise std"));
        let obs = Observation {
            scans: vec![vec![0.0; cfg.num_beams]; cfg.num_agents],
            collisions: vec![false; cfg.num_agents],
            collision_idx: vec![-1; cfg.num_agents],
        };
        Self {
            cfg,
            agents,
            map,
            scanner,
            beams,
            obs,
            noise,
        }
    }

    /// Replaces the map, for example after rendering static obstacles into it.
    pub fn set_map(&mut self, map: Arc<GridMap>) {
        self.map = map;
    }

    /// Resets agents to `poses` (`[x, y, yaw]`) and returns the first observation
    /// by stepping once with zero input, as `F110Env.reset` does.
    pub fn reset(&mut self, poses: &[[f64; 3]]) -> &Observation {
        assert_eq!(poses.len(), self.agents.len(), "one pose per agent");
        for (i, (agent, pose)) in self.agents.iter_mut().zip(poses).enumerate() {
            agent.state = [0.0; 7];
            agent.state[0] = pose[0];
            agent.state[1] = pose[1];
            agent.state[4] = pose[2];
            agent.in_collision = false;
            agent.steer_buffer.clear();
            agent.rng = ChaCha8Rng::seed_from_u64(self.cfg.seed.wrapping_add(i as u64));
        }
        let zeros = vec![[0.0, 0.0]; self.agents.len()];
        self.step(&zeros)
    }

    /// Advances one physics step. `controls[i] = [steer, speed]`.
    pub fn step(&mut self, controls: &[[f64; 2]]) -> &Observation {
        assert_eq!(controls.len(), self.agents.len(), "one control per agent");
        let p = self.cfg.params;
        let dt = self.cfg.time_step;
        let method = self.cfg.integrator;

        for (i, agent) in self.agents.iter_mut().enumerate() {
            let [raw_steer, speed] = controls[i];
            // Two-step steering actuation delay.
            let steer = if agent.steer_buffer.len() < STEER_BUFFER_SIZE {
                0.0
            } else {
                agent
                    .steer_buffer
                    .pop_back()
                    .expect("buffer holds two values")
            };
            agent.steer_buffer.push_front(raw_steer);

            if !agent.in_collision {
                let (accl, sv) = pid(speed, steer, agent.state[3], agent.state[2], &p);
                agent.state = integrate(&agent.state, [sv, accl], dt, &p, method);
                if agent.state[4] > TAU {
                    agent.state[4] -= TAU;
                } else if agent.state[4] < 0.0 {
                    agent.state[4] += TAU;
                }
            }

            let yaw = agent.state[4];
            let laser = [
                agent.state[0] + LASER_DISTANCE * yaw.cos(),
                agent.state[1] + LASER_DISTANCE * yaw.sin(),
                yaw,
            ];
            let scan = &mut self.obs.scans[i];
            self.scanner.scan_into(&self.map, laser, scan);
            if let Some(noise) = &self.noise {
                for r in scan.iter_mut() {
                    *r += noise.sample(&mut agent.rng);
                }
            }
        }

        self.check_vehicle_collisions();

        let poses: Vec<[f64; 3]> = self.agents.iter().map(Agent::pose).collect();
        for i in 0..self.agents.len() {
            self.check_environment_collision(i);
            for (j, opp) in poses.iter().enumerate() {
                if j != i {
                    let v = collision::vertices(*opp, p.length, p.width);
                    ray_cast_agent(poses[i], &mut self.obs.scans[i], &self.beams, &v);
                }
            }
            if self.agents[i].in_collision {
                self.obs.collisions[i] = true;
            }
        }
        &self.obs
    }

    fn check_environment_collision(&mut self, i: usize) {
        let agent = &mut self.agents[i];
        if agent.state[3] == 0.0 && agent.in_collision {
            return;
        }
        let hit = check_ttc(&self.obs.scans[i], agent.state[3], &self.beams, TTC_THRESH);
        if hit {
            agent.state[3] = 0.0;
            agent.state[5] = 0.0;
            agent.state[6] = 0.0;
        }
        agent.in_collision = hit;
    }

    fn check_vehicle_collisions(&mut self) {
        let p = self.cfg.params;
        let n = self.agents.len();
        let verts: Vec<_> = self
            .agents
            .iter()
            .map(|a| collision::vertices(a.pose(), p.length, p.width))
            .collect();
        self.obs.collisions.fill(false);
        self.obs.collision_idx.fill(-1);
        for i in 0..n {
            for j in i + 1..n {
                if collision::collide(&verts[i], &verts[j]) {
                    self.obs.collisions[i] = true;
                    self.obs.collisions[j] = true;
                    self.obs.collision_idx[i] = j as i32;
                    self.obs.collision_idx[j] = i as i32;
                }
            }
        }
    }

    pub fn observation(&self) -> &Observation {
        &self.obs
    }
}

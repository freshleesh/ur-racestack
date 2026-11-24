"""PPO for the `ppo` zoo driver.

Algorithm: J. Schulman, F. Wolski, P. Dhariwal, A. Radford, O. Klimov, "Proximal Policy
Optimization Algorithms", arXiv 1707.06347 (2017), with generalised advantage estimation
(J. Schulman et al., "High-Dimensional Continuous Control Using Generalized Advantage
Estimation", ICLR 2016). Written from the papers; no RL library is used.

Environment: the `rl_env` Rust example (bench sim, 1080 beams, 25 Hz), observation = 108
min-pooled scan bins / 10 m, speed / 8, last steer / s_max; action in [-1, 1]^2. See
`crates/unicorn-bench/examples/rl_env.rs` for the reward.

Policy: Gaussian with state-independent log std; mean and value from separate MLPs
(110-128-128, tanh). The exported ONNX model is the mean network clamped to [-1, 1].

Usage: ppo.py <out_dir> <total_steps> <wall_budget_s> <seed>
Training tracks are fixed in TRAIN below; nothing else is read.
"""
import json, os, sys, time
os.environ.setdefault("CUDA_VISIBLE_DEVICES", "")
import numpy as np
import torch
from torch import nn

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from envclient import RlEnv, N_OBS  # noqa: E402

TRAIN = ["Austin", "BrandsHatch", "Budapest", "Catalunya", "Hockenheim", "Melbourne", "Monza",
         "MoscowRaceway", "Nuerburgring", "Sakhir", "Sepang", "Shanghai", "Silverstone", "Sochi"]
N_ENVS, T_ROLL = 7, 512
GAMMA, LAM, CLIP, EPOCHS, MB, LR = 0.99, 0.95, 0.2, 10, 512, 3e-4
VF_COEF, ENT_COEF, MAX_GN = 0.5, 0.0, 0.5

torch.set_num_threads(1)


def mlp(n_in, n_out):
    return nn.Sequential(nn.Linear(n_in, 128), nn.Tanh(), nn.Linear(128, 128), nn.Tanh(), nn.Linear(128, n_out))


class ActorCritic(nn.Module):
    def __init__(self):
        super().__init__()
        self.mu = mlp(N_OBS, 2)
        self.v = mlp(N_OBS, 1)
        self.log_std = nn.Parameter(torch.full((2,), -0.5))

    def dist(self, x):
        return torch.distributions.Normal(self.mu(x), self.log_std.exp())


class Export(nn.Module):
    def __init__(self, mu):
        super().__init__()
        self.mu = mu

    def forward(self, x):
        return torch.clamp(self.mu(x), -1.0, 1.0)


def export(model, path):
    torch.onnx.export(Export(model.mu).eval(), (torch.zeros(1, N_OBS),), path, dynamo=False,
                      opset_version=17, input_names=["obs"], output_names=["action"])


def main():
    out, total, budget, seed = sys.argv[1], int(sys.argv[2]), float(sys.argv[3]), int(sys.argv[4])
    os.makedirs(out, exist_ok=True)
    root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
    exe = os.path.join(root, "target/unicorn-zoo/release/examples/rl_env")
    torch.manual_seed(seed); rng = np.random.default_rng(seed)
    envs = [RlEnv(exe, ["f1tenth:" + t for t in TRAIN[i::N_ENVS]], root) for i in range(N_ENVS)]
    model = ActorCritic()
    opt = torch.optim.Adam(model.parameters(), lr=LR)
    obs = np.stack([e.reset(int(rng.integers(1 << 30)), int(rng.integers(1 << 62))) for e in envs])
    ep_ret = np.zeros(N_ENVS); ep_len = np.zeros(N_ENVS, int)
    log, recent = [], []
    best_lap_rate, steps, t0, it = -1.0, 0, time.time(), 0
    while steps < total and time.time() - t0 < budget:
        buf_o = np.zeros((T_ROLL, N_ENVS, N_OBS), np.float32); buf_a = np.zeros((T_ROLL, N_ENVS, 2), np.float32)
        buf_lp = np.zeros((T_ROLL, N_ENVS), np.float32); buf_r = np.zeros((T_ROLL, N_ENVS), np.float32)
        buf_d = np.zeros((T_ROLL, N_ENVS), np.float32); buf_v = np.zeros((T_ROLL + 1, N_ENVS), np.float32)
        for t in range(T_ROLL):
            with torch.no_grad():
                x = torch.from_numpy(obs)
                d = model.dist(x); a = d.sample()
                buf_lp[t] = d.log_prob(a).sum(-1).numpy(); buf_v[t] = model.v(x).squeeze(-1).numpy()
            buf_o[t] = obs; buf_a[t] = a.numpy()
            for i, e in enumerate(envs):
                o, r, done, info = e.step(np.clip(buf_a[t, i], -1, 1))
                buf_r[t, i] = r; buf_d[t, i] = done; ep_ret[i] += r; ep_len[i] += 1
                if done:
                    recent.append({"ret": ep_ret[i], "len": int(ep_len[i]), "lap": info["lap"],
                                   "crash": info["crashed"], "progress": info["progress"]})
                    ep_ret[i] = 0; ep_len[i] = 0
                    o = e.reset(int(rng.integers(1 << 30)), int(rng.integers(1 << 62)))
                obs[i] = o
        steps += T_ROLL * N_ENVS
        with torch.no_grad():
            buf_v[T_ROLL] = model.v(torch.from_numpy(obs)).squeeze(-1).numpy()
        adv = np.zeros_like(buf_r); last = np.zeros(N_ENVS)
        for t in reversed(range(T_ROLL)):
            nonterm = 1.0 - buf_d[t]
            delta = buf_r[t] + GAMMA * buf_v[t + 1] * nonterm - buf_v[t]
            last = delta + GAMMA * LAM * nonterm * last
            adv[t] = last
        ret = adv + buf_v[:T_ROLL]
        O = torch.from_numpy(buf_o.reshape(-1, N_OBS)); A = torch.from_numpy(buf_a.reshape(-1, 2))
        LP = torch.from_numpy(buf_lp.reshape(-1)); ADV = torch.from_numpy(adv.reshape(-1))
        RET = torch.from_numpy(ret.reshape(-1))
        ADV = (ADV - ADV.mean()) / (ADV.std() + 1e-8)
        n = len(O)
        for _ in range(EPOCHS):
            perm = torch.randperm(n)
            for s in range(0, n, MB):
                b = perm[s:s + MB]
                d = model.dist(O[b]); lp = d.log_prob(A[b]).sum(-1)
                ratio = (lp - LP[b]).exp()
                pl = -torch.min(ratio * ADV[b], ratio.clamp(1 - CLIP, 1 + CLIP) * ADV[b]).mean()
                vl = ((model.v(O[b]).squeeze(-1) - RET[b]) ** 2).mean()
                loss = pl + VF_COEF * vl - ENT_COEF * d.entropy().sum(-1).mean()
                opt.zero_grad(); loss.backward()
                nn.utils.clip_grad_norm_(model.parameters(), MAX_GN); opt.step()
        it += 1
        last_eps = recent[-100:]
        lap_rate = float(np.mean([e["lap"] for e in last_eps])) if last_eps else 0.0
        entry = {"iter": it, "steps": steps, "t_s": round(time.time() - t0, 1), "episodes": len(recent),
                 "mean_return_100": float(np.mean([e["ret"] for e in last_eps])) if last_eps else None,
                 "lap_rate_100": lap_rate,
                 "crash_rate_100": float(np.mean([e["crash"] for e in last_eps])) if last_eps else None,
                 "mean_progress_100": float(np.mean([e["progress"] for e in last_eps])) if last_eps else None,
                 "std": model.log_std.exp().tolist()}
        log.append(entry); print(json.dumps(entry), flush=True)
        if len(last_eps) >= 50 and lap_rate > best_lap_rate:
            best_lap_rate = lap_rate
            export(model, os.path.join(out, "ppo_best.onnx"))
        if it % 50 == 0:
            export(model, os.path.join(out, "ppo_last.onnx"))
    export(model, os.path.join(out, "ppo_last.onnx"))
    with open(os.path.join(out, "ppo_train.json"), "w") as f:
        json.dump({"train_tracks": TRAIN, "seed": seed, "steps": steps, "wall_s": time.time() - t0,
                   "best_lap_rate_100": best_lap_rate, "hyper": {"n_envs": N_ENVS, "t_roll": T_ROLL,
                   "gamma": GAMMA, "lam": LAM, "clip": CLIP, "epochs": EPOCHS, "mb": MB, "lr": LR},
                   "log": log}, f, indent=1)
    for e in envs:
        e.close()


if __name__ == "__main__":
    main()

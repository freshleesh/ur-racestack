//! CCMA, curvature, NNLS, small SLSQP problems and the grid filter against the originals.

mod common;

use common::*;
use unicorn_overtake::ccma::Ccma;
use unicorn_overtake::grid_filter::GridFilter;
use unicorn_overtake::head_curv::calc_head_curv_open;
use unicorn_overtake::slsqp::{minimize, Options, Problem, Workspace};

#[test]
fn ccma_matches_forzaeth_package() {
    let data = fixture();
    let cases = data["components"]["ccma"].as_array().unwrap();
    assert!(cases.len() >= 11);
    let mut worst = 0.0f64;
    for c in cases {
        let mut f = Ccma::new(
            c["w_ma"].as_u64().unwrap() as usize,
            c["w_cc"].as_u64().unwrap() as usize,
        );
        let out = f.filter(&pts(&c["input"])).unwrap();
        let want = pts(&c["output"]);
        assert_eq!(out.len(), want.len());
        for (a, b) in out.iter().zip(&want) {
            worst = worst.max((a[0] - b[0]).abs()).max((a[1] - b[1]).abs());
        }
    }
    println!("ccma worst {worst:e}");
    assert!(worst < 1e-10, "{worst}");
}

#[test]
fn head_curv_matches_tph() {
    let data = fixture();
    for c in data["components"]["head_curv"].as_array().unwrap() {
        let (psi, kappa) = calc_head_curv_open(&pts(&c["input"]), 0.1).unwrap();
        for (a, b) in psi.iter().zip(floats(&c["psi"])) {
            assert!((a - b).abs() < 1e-12, "psi {a} {b}");
        }
        for (a, b) in kappa.iter().zip(floats(&c["kappa"])) {
            assert!((a - b).abs() < 1e-10, "kappa {a} {b}");
        }
    }
}

#[test]
fn nnls_matches_scipy() {
    let data = fixture();
    let cases = data["components"]["nnls"].as_array().unwrap();
    let (mut worst, mut worst_r, mut compared) = (0.0f64, 0.0f64, 0);
    for c in cases {
        let (m, n) = (
            c["m"].as_u64().unwrap() as usize,
            c["n"].as_u64().unwrap() as usize,
        );
        let (x, rnorm, info) =
            unicorn_overtake::nnls(m, n, &floats(&c["a"]), &floats(&c["b"])).unwrap();
        if c["ok"].as_bool() == Some(false) {
            assert_eq!(
                info, 3,
                "scipy raised on the iteration limit, so should this"
            );
            continue;
        }
        assert_eq!(info, 1);
        compared += 1;
        worst_r = worst_r.max((rnorm - num(&c["rnorm"])).abs());
        for (a, b) in x.iter().zip(floats(&c["x"])) {
            worst = worst.max((a - b).abs());
        }
    }
    println!("nnls compared {compared}, worst x {worst:e}, worst rnorm {worst_r:e}");
    assert!(compared > 150);
    // A fifth of the cases repeat a column and random square systems can be ill-conditioned, so
    // x carries rounding that the residual does not.
    assert!(worst < 1e-7, "{worst}");
    assert!(worst_r < 1e-11, "{worst_r}");
}

struct Named {
    fun: fn(&[f64]) -> f64,
    cons: fn(&[f64], &mut [f64]),
}

impl Problem for Named {
    fn objective(&self, x: &[f64]) -> f64 {
        (self.fun)(x)
    }
    fn constraints(&self, x: &[f64], out: &mut [f64]) {
        (self.cons)(x, out)
    }
}

fn rosen(x: &[f64]) -> f64 {
    (1.0 - x[0]).powi(2) + 100.0 * (x[1] - x[0] * x[0]).powi(2)
}

#[test]
fn small_problems_match_scipy() {
    let data = fixture();
    let none = |_: &[f64], _: &mut [f64]| {};
    let inf = (f64::NEG_INFINITY, f64::INFINITY);
    type Case = (&'static str, Named, Vec<f64>, Vec<(f64, f64)>, usize, usize);
    let cases: Vec<Case> = vec![
        (
            "rosen_bounds",
            Named {
                fun: rosen,
                cons: none,
            },
            vec![-1.2, 1.0],
            vec![(-2.0, 0.5), (-2.0, 2.0)],
            0,
            0,
        ),
        (
            "rosen_circle",
            Named {
                fun: rosen,
                cons: |x, c| c[0] = 1.0 - x[0] * x[0] - x[1] * x[1],
            },
            vec![0.0, 0.0],
            vec![inf, inf],
            0,
            1,
        ),
        (
            "rosen_eq_no_bounds",
            Named {
                fun: rosen,
                cons: |x, c| c[0] = x[0] + x[1] - 1.0,
            },
            vec![0.5, 0.0],
            vec![inf, inf],
            1,
            1,
        ),
        (
            "hs071",
            Named {
                fun: |x| x[0] * x[3] * (x[0] + x[1] + x[2]) + x[2],
                cons: |x, c| {
                    c[0] = x[0] * x[0] + x[1] * x[1] + x[2] * x[2] + x[3] * x[3] - 40.0;
                    c[1] = x[0] * x[1] * x[2] * x[3] - 25.0;
                },
            },
            vec![1.0, 5.0, 5.0, 1.0],
            vec![(1.0, 5.0); 4],
            1,
            2,
        ),
        (
            "incompatible_ineq",
            Named {
                fun: |x| x[0] * x[0] + x[1] * x[1],
                cons: |x, c| {
                    c[0] = x[0] - 1.0;
                    c[1] = -x[0] - 1.0;
                },
            },
            vec![0.5, 0.5],
            vec![inf, inf],
            0,
            2,
        ),
        (
            "overdetermined_eq",
            Named {
                fun: |x| x[0] * x[0],
                cons: |x, c| {
                    c[0] = x[0] - 1.0;
                    c[1] = x[0] + 1.0;
                },
            },
            vec![1.0],
            vec![inf],
            2,
            2,
        ),
        (
            "iter_limit_shape",
            Named {
                fun: |x| x.iter().map(|v| (v - 1.0).powi(4)).sum(),
                cons: none,
            },
            vec![5.0, -3.0, 2.0],
            vec![(-10.0, 10.0); 3],
            0,
            0,
        ),
        (
            "unconstrained",
            Named {
                fun: |x| (x[0] - 3.0).powi(2) + (x[1] + 1.0).powi(2),
                cons: none,
            },
            vec![0.0, 0.0],
            vec![inf, inf],
            0,
            0,
        ),
    ];
    let mut ws = Workspace::default();
    for (name, p, x0, bounds, meq, m) in cases {
        let want = data["components"]["slsqp"]
            .as_array()
            .unwrap()
            .iter()
            .find(|c| c["name"].as_str() == Some(name))
            .unwrap();
        let got = minimize(&p, &x0, &bounds, meq, m, Options::default(), &mut ws).unwrap();
        println!(
            "{name}: status {} vs {}, nit {} vs {}, nfev {} vs {}, fun {:.9} vs {:.9}, x {:?} vs {:?}",
            got.status, want["status"], got.nit, want["nit"], got.nfev, want["nfev"], got.fun,
            num(&want["fun"]), ws.x(), floats(&want["x"])
        );
        assert_eq!(got.status, want["status"].as_i64().unwrap(), "{name}");
        // The incompatible problem has no solution. Both sides take noise-sized steps in the
        // augmented subproblem (rho = 100 amplifies rounding to ~1e-12) and line-search decisions
        // on differences of that size then diverge, so only the neighbourhood can match.
        let tol = if name == "incompatible_ineq" {
            2e-3
        } else {
            1e-5
        };
        for (a, b) in ws.x().iter().zip(floats(&want["x"])) {
            assert!((a - b).abs() < tol, "{name}: {a} vs {b}");
        }
    }
}

#[test]
fn grid_filter_matches_opencv_erosion() {
    let data = fixture();
    let g = &data["components"]["grid"];
    let occ = occupancy();
    assert_eq!(occ.width as u64, g["width"].as_u64().unwrap());
    let free = occ.data.iter().filter(|&&v| v != 100).count();
    assert_eq!(free as u64, g["free_cells"].as_u64().unwrap());
    let mut f = GridFilter::new(7);
    f.map_callback(&occ).unwrap();
    let eroded = f.eroded().unwrap().iter().filter(|&&v| v).count();
    assert_eq!(eroded as u64, g["eroded_free"].as_u64().unwrap());
    for p in g["probes"].as_array().unwrap() {
        let (x, y) = (num(&p[0]), num(&p[1]));
        assert_eq!(f.is_point_inside(x, y), p[2].as_bool().unwrap(), "{x} {y}");
    }
}

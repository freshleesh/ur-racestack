//! `scipy.optimize.fmin(f, x0=scalar, disp=False)` for one variable: the Nelder-Mead loop of
//! `scipy.optimize._optimize._minimize_neldermead` with its default parameters.

const XATOL: f64 = 1e-4;
const FATOL: f64 = 1e-4;
const NONZDELT: f64 = 0.05;
const ZDELT: f64 = 0.00025;

/// Returns the best point. `maxiter = maxfun = 200 * N` as in scipy.
pub fn fmin1(mut f: impl FnMut(f64) -> f64, x0: f64) -> f64 {
    const MAX: usize = 200;
    let (rho, chi, psi, sigma) = (1.0, 2.0, 0.5, 0.5);
    let y = if x0 != 0.0 {
        (1.0 + NONZDELT) * x0
    } else {
        ZDELT
    };
    let mut sim = [x0, y];
    let mut fsim = [f64::INFINITY; 2];
    let mut fcalls = 0usize;
    fsim[0] = f(sim[0]);
    fsim[1] = f(sim[1]);
    fcalls += 2;
    // np.argsort on two elements keeps the order on ties.
    let sort = |sim: &mut [f64; 2], fsim: &mut [f64; 2]| {
        if fsim[1] < fsim[0] {
            sim.swap(0, 1);
            fsim.swap(0, 1);
        }
    };
    sort(&mut sim, &mut fsim);
    let mut iterations = 1usize;
    while fcalls < MAX && iterations < MAX {
        if (sim[1] - sim[0]).abs() <= XATOL && (fsim[0] - fsim[1]).abs() <= FATOL {
            break;
        }
        let xbar = sim[0];
        let xr = (1.0 + rho) * xbar - rho * sim[1];
        let fxr = f(xr);
        fcalls += 1;
        let mut doshrink = false;
        if fxr < fsim[0] {
            let xe = (1.0 + rho * chi) * xbar - rho * chi * sim[1];
            let fxe = f(xe);
            fcalls += 1;
            if fxe < fxr {
                sim[1] = xe;
                fsim[1] = fxe;
            } else {
                sim[1] = xr;
                fsim[1] = fxr;
            }
            // scipy's next branch tests `fxr < fsim[-2]`. With one variable fsim[-2] is fsim[0], which
            // has just failed, so it cannot be taken and is left out.
        } else {
            if fxr < fsim[1] {
                let xc = (1.0 + psi * rho) * xbar - psi * rho * sim[1];
                let fxc = f(xc);
                fcalls += 1;
                if fxc <= fxr {
                    sim[1] = xc;
                    fsim[1] = fxc;
                } else {
                    doshrink = true;
                }
            } else {
                let xcc = (1.0 - psi) * xbar + psi * sim[1];
                let fxcc = f(xcc);
                fcalls += 1;
                if fxcc < fsim[1] {
                    sim[1] = xcc;
                    fsim[1] = fxcc;
                } else {
                    doshrink = true;
                }
            }
            if doshrink {
                sim[1] = sim[0] + sigma * (sim[1] - sim[0]);
                fsim[1] = f(sim[1]);
                fcalls += 1;
            }
        }
        iterations += 1;
        sort(&mut sim, &mut fsim);
    }
    sim[0]
}

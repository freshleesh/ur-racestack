//! /ff/debug of a bag as CSV (bag log time first): t,e,e_psi,kappa_ff,kappa_cmd,delta,v_cmd,g,s,v,yaw_rate,on_line[,s_glob,w,plan_off]
//!
//!     ffdump <bag> <out.csv>
use std::path::PathBuf;
use unicorn_vehid::bag::{for_each, Cdr};

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let (Some(bag), Some(out)) = (a.first().map(PathBuf::from), a.get(1)) else {
        eprintln!("usage: ffdump <bag> <out.csv>");
        std::process::exit(2);
    };
    let mut s = String::from("t,e,e_psi,kappa_ff,kappa_cmd,delta,v_cmd,g,s,v,yaw_rate,on_line,s_glob,w,plan_off\n");
    for_each(&bag, &["/ff/debug"], |_, t, m| {
        let Some(mut c) = Cdr::new(m) else { return };
        if c.layout().is_none() {
            return;
        }
        let Some(n) = c.u32() else { return };
        let Some(d) = c.f64s(n as usize) else { return };
        let mut row = vec![format!("{t:.4}")];
        for i in 0..14 {
            row.push(d.get(i).map_or("nan".into(), |x| format!("{x:.5}")));
        }
        s.push_str(&row.join(","));
        s.push('\n');
    })
    .unwrap();
    std::fs::write(out, s).unwrap();
}

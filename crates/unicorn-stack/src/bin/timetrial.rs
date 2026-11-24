//! `timetrial [--map f] [--duration 45] [--speed-scale 1.0] [--noise] [--summary out.json]`

use std::path::PathBuf;
use std::process::ExitCode;
use unicorn_stack::timetrial::{run, Options};

fn main() -> ExitCode {
    let mut opts = Options {
        stack_root: PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../unicorn-racing-stack"),
        map: "f".into(),
        duration: 45.0,
        speed_scale: 1.0,
        noise: false,
        record_trace: false,
    };
    let mut summary_path = None;
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        let mut value = || args.next().unwrap_or_else(|| panic!("{arg} needs a value"));
        match arg.as_str() {
            "--map" => opts.map = value(),
            "--duration" => opts.duration = value().parse().expect("--duration takes a number"),
            "--speed-scale" => {
                opts.speed_scale = value().parse().expect("--speed-scale takes a number")
            }
            "--noise" => opts.noise = true,
            "--summary" => summary_path = Some(value()),
            "--stack-root" => opts.stack_root = value().into(),
            other => {
                eprintln!("unknown argument: {other}");
                return ExitCode::from(2);
            }
        }
    }
    match run(&opts) {
        Ok((summary, _)) => {
            let text = serde_json::to_string_pretty(&summary).expect("summary is plain data");
            println!("{text}");
            if let Some(path) = summary_path {
                if let Err(e) = std::fs::write(&path, &text) {
                    eprintln!("cannot write {path}: {e}");
                    return ExitCode::FAILURE;
                }
            }
            ExitCode::SUCCESS
        }
        Err(e) => {
            eprintln!("error: {e}");
            ExitCode::FAILURE
        }
    }
}

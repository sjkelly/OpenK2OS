//! k2pa: static pure-Rust pressure advance math for the Creality K2.
//!
//!   k2pa cal-run <dir> <name>   drop-in for `pa_analysis.py <dir> <name>`
//!   k2pa step-response          pa_tester StepResponseTest fits (JSON stdin)
//!   k2pa overshoot-eval         one SearchOvershootTest test move (JSON stdin)
//!   k2pa search-overshoot       PAPosterior + corrected PA (JSON stdin)
//!
//! Results are printed to stdout as JSON exactly as CPython's `json.dumps`
//! would print them; errors go to stderr with a non-zero exit status.

mod cal_run;
mod pyfmt;
mod search_overshoot;
mod stats;
mod step_response;

use std::io::{self, Read, Write};
use std::path::Path;
use std::process::ExitCode;

const USAGE: &str = "usage: k2pa cal-run <dir> <name>\n       \
k2pa step-response | overshoot-eval | search-overshoot  (JSON on stdin)\n       \
k2pa --version";

fn stdin_json<T: serde::de::DeserializeOwned>() -> Result<T, String> {
    let mut buf = String::new();
    io::stdin().read_to_string(&mut buf).map_err(|e| format!("reading stdin: {}", e))?;
    serde_json::from_str(&buf).map_err(|e| format!("invalid JSON input: {}", e))
}

fn run(args: &[String]) -> Result<Option<pyfmt::Json>, String> {
    match args.first().map(|s| s.as_str()) {
        Some("--version") | Some("-V") => {
            println!("k2pa {}", env!("CARGO_PKG_VERSION"));
            Ok(None)
        }
        Some("--help") | Some("-h") => {
            println!("{}", USAGE);
            Ok(None)
        }
        Some("cal-run") if args.len() == 3 => cal_run::run(Path::new(&args[1]), &args[2]).map(Some),
        Some("step-response") => step_response::run(stdin_json()?).map(Some),
        Some("overshoot-eval") => Ok(Some(search_overshoot::run_overshoot_eval(stdin_json()?))),
        Some("search-overshoot") => search_overshoot::run_search_overshoot(stdin_json()?).map(Some),
        _ => Err(USAGE.to_string()),
    }
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match run(&args) {
        Ok(Some(json)) => {
            let mut out = io::stdout().lock();
            if writeln!(out, "{}", pyfmt::dumps(&json)).and_then(|_| out.flush()).is_err() {
                return ExitCode::FAILURE;
            }
            ExitCode::SUCCESS
        }
        Ok(None) => ExitCode::SUCCESS,
        Err(msg) => {
            eprintln!("k2pa: {}", msg);
            ExitCode::FAILURE
        }
    }
}

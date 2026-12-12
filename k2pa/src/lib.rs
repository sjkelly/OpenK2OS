//! k2pa: static pure-Rust pressure advance & input shaper math for Creality K2.
//!
//!   k2pa cal-run <dir> <name>   drop-in for `pa_analysis.py <dir> <name>`
//!   k2pa step-response          pa_tester StepResponseTest fits (JSON stdin)
//!   k2pa overshoot-eval         one SearchOvershootTest test move (JSON stdin)
//!   k2pa search-overshoot       PAPosterior + corrected PA (JSON stdin)
//!   k2pa shaper-psd             Welch PSD calc_freq_response (JSON stdin)
//!   k2pa shaper-fit             Input shaper auto-tuner fit (JSON stdin)
//!   k2pa shaper-calibrate       End-to-end Welch PSD + shaper fit (JSON stdin)
//!   k2pa lis2dw-unpack          Decode packed LIS2DW sample blocks (JSON stdin)
//!
//! Results are printed to stdout as JSON exactly as CPython's `json.dumps`
//! would print them; errors go to stderr with a non-zero exit status.

pub mod cal_run;
pub mod pyfmt;
pub mod search_overshoot;
pub mod shaper;
pub mod smart_flush;
pub mod stats;
pub mod step_response;

use std::io::{self, Read, Write};
use std::path::Path;

const USAGE: &str = "usage: k2pa cal-run <dir> <name>\n       \
k2pa step-response | overshoot-eval | search-overshoot | smart-flush  (JSON on stdin)\n       \
k2pa shaper-psd | shaper-fit | shaper-calibrate | lis2dw-unpack  (JSON on stdin)\n       \
k2pa --version";

fn stdin_json<T: serde::de::DeserializeOwned>() -> Result<T, String> {
    let mut buf = String::new();
    io::stdin()
        .read_to_string(&mut buf)
        .map_err(|e| format!("reading stdin: {}", e))?;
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
        Some("cal-run") if args.len() == 3 => {
            cal_run::run(Path::new(&args[1]), &args[2]).map(Some)
        }
        Some("step-response") => step_response::run(stdin_json()?).map(Some),
        Some("overshoot-eval") => Ok(Some(search_overshoot::run_overshoot_eval(stdin_json()?))),
        Some("search-overshoot") => search_overshoot::run_search_overshoot(stdin_json()?).map(Some),
        Some("smart-flush") => smart_flush::run_cli(stdin_json()?).map(Some),
        Some("shaper-psd") => shaper::run_shaper_psd(stdin_json()?).map(Some),
        Some("shaper-fit") => shaper::run_shaper_fit(stdin_json()?).map(Some),
        Some("shaper-calibrate") => shaper::run_shaper_calibrate(stdin_json()?).map(Some),
        Some("lis2dw-unpack") => shaper::run_lis2dw_unpack(stdin_json()?).map(Some),
        _ => Err(USAGE.to_string()),
    }
}

pub fn cli_main() -> i32 {
    cli_main_args(std::env::args().collect())
}

pub fn cli_main_args(raw_args: Vec<String>) -> i32 {
    let args: &[String] = if raw_args.len() > 1 {
        &raw_args[1..]
    } else {
        &[]
    };
    match run(args) {
        Ok(Some(json)) => {
            let mut out = io::stdout().lock();
            if writeln!(out, "{}", pyfmt::dumps(&json))
                .and_then(|_| out.flush())
                .is_err()
            {
                return 1;
            }
            0
        }
        Ok(None) => 0,
        Err(msg) => {
            eprintln!("k2pa: {}", msg);
            1
        }
    }
}

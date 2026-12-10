use std::env;
use std::ffi::OsStr;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::str::FromStr;

use k2gcode::{preprocess_file, Mode, PreprocessOptions, PreprocessSummary};

fn print_help(prog: &str) {
    println!(
        "\
k2gcode {ver}
Streaming constant-memory G-code exclude_object preprocessor for Klipper & Moonraker

USAGE:
  {prog} preprocess [OPTIONS] <gcode_path> [more_files...]
  {prog} [OPTIONS] <file1.gcode> [file2.gcode ...]

OPTIONS:
  -m, --mode <MODE>            Slicer dialect: auto|slicer|m486|cura|ideamaker [default: auto]
      --output <OUT_PATH>      Write processed G-code to <OUT_PATH> instead of atomic in-place rewrite
      --output-suffix <SUFFIX> Write to <stem><SUFFIX><ext> (preprocess-cancellation compatible)
      --json                   Emit JSON summary (objects_defined, bytes_in, bytes_out, already_processed)
      --disable-shapely        Accepted no-op flag for preprocess-cancellation CLI compatibility
  -h, --help                   Show this help message
  -V, --version                Show version information",
        ver = env!("CARGO_PKG_VERSION"),
        prog = prog
    );
}

fn with_output_suffix(path: &Path, suffix: &str) -> PathBuf {
    let parent = path.parent().unwrap_or_else(|| Path::new(""));
    let stem = path.file_stem().and_then(OsStr::to_str).unwrap_or("output");
    let ext = path.extension().and_then(OsStr::to_str);
    let new_name = match ext {
        Some(e) if !e.is_empty() => format!("{}{}.{}", stem, suffix, e),
        _ => format!("{}{}", stem, suffix),
    };
    if parent.as_os_str().is_empty() {
        PathBuf::from(new_name)
    } else {
        parent.join(new_name)
    }
}

fn is_dropin_prog_name(prog: &str) -> bool {
    let base = Path::new(prog)
        .file_name()
        .and_then(OsStr::to_str)
        .unwrap_or(prog);
    base.contains("preprocess-cancellation") || base.contains("preprocess_cancellation")
}

fn run() -> Result<(), (String, u8)> {
    let raw_args: Vec<String> = env::args().collect();
    let prog = raw_args
        .first()
        .cloned()
        .unwrap_or_else(|| "k2gcode".to_string());

    let mut idx = 1usize;
    let mut is_subcommand_preprocess = false;
    if raw_args.get(1).map(String::as_str) == Some("preprocess") {
        is_subcommand_preprocess = true;
        idx = 2;
    }

    let mut mode = Mode::Auto;
    let mut output_path: Option<PathBuf> = None;
    let mut output_suffix: Option<String> = None;
    let mut json_output = false;
    let mut files: Vec<PathBuf> = Vec::new();
    let mut positional_only = false;

    while idx < raw_args.len() {
        let arg = &raw_args[idx];
        if positional_only {
            files.push(PathBuf::from(arg));
            idx += 1;
            continue;
        }

        match arg.as_str() {
            "--" => {
                positional_only = true;
                idx += 1;
            }
            "-h" | "--help" => {
                print_help(&prog);
                return Ok(());
            }
            "-V" | "--version" => {
                println!("k2gcode {}", env!("CARGO_PKG_VERSION"));
                return Ok(());
            }
            "--json" => {
                json_output = true;
                idx += 1;
            }
            "--disable-shapely" => {
                idx += 1;
            }
            "-m" | "--mode" => {
                let Some(val) = raw_args.get(idx + 1) else {
                    return Err(("--mode requires an argument".to_string(), 2));
                };
                mode = Mode::from_str(val).map_err(|e| (e, 2))?;
                idx += 2;
            }
            "--output" => {
                let Some(val) = raw_args.get(idx + 1) else {
                    return Err(("--output requires a path argument".to_string(), 2));
                };
                output_path = Some(PathBuf::from(val));
                idx += 2;
            }
            "--output-suffix" => {
                let Some(val) = raw_args.get(idx + 1) else {
                    return Err(("--output-suffix requires a suffix argument".to_string(), 2));
                };
                output_suffix = Some(val.clone());
                idx += 2;
            }
            "-o" => {
                let Some(val) = raw_args.get(idx + 1) else {
                    return Err(("-o requires an argument".to_string(), 2));
                };
                if is_subcommand_preprocess {
                    output_path = Some(PathBuf::from(val));
                } else {
                    output_suffix = Some(val.clone());
                }
                idx += 2;
            }
            _ if arg.starts_with("--mode=") => {
                let val = &arg["--mode=".len()..];
                mode = Mode::from_str(val).map_err(|e| (e, 2))?;
                idx += 1;
            }
            _ if arg.starts_with("--output=") => {
                let val = &arg["--output=".len()..];
                output_path = Some(PathBuf::from(val));
                idx += 1;
            }
            _ if arg.starts_with("--output-suffix=") => {
                let val = &arg["--output-suffix=".len()..];
                output_suffix = Some(val.to_string());
                idx += 1;
            }
            _ if arg.starts_with('-') && arg.len() > 1 => {
                return Err((format!("unknown option '{}'", arg), 2));
            }
            _ => {
                files.push(PathBuf::from(arg));
                idx += 1;
            }
        }
    }

    if files.is_empty() {
        if !is_subcommand_preprocess && is_dropin_prog_name(&prog) {
            // `preprocess-cancellation` with zero positional args exits 0
            return Ok(());
        }
        return Err((
            "missing <gcode_path> argument (run with --help for usage)".to_string(),
            2,
        ));
    }

    if output_path.is_some() && output_suffix.is_some() {
        return Err((
            "cannot combine --output and --output-suffix".to_string(),
            2,
        ));
    }
    if output_path.is_some() && files.len() > 1 {
        return Err((
            "--output cannot be used with multiple input files".to_string(),
            2,
        ));
    }

    let mut summaries: Vec<PreprocessSummary> = Vec::with_capacity(files.len());
    let mut had_error = false;

    for file in &files {
        let resolved_out = if let Some(ref out) = output_path {
            Some(out.clone())
        } else {
            output_suffix
                .as_ref()
                .map(|sfx| with_output_suffix(file, sfx))
        };

        let opts = PreprocessOptions {
            mode,
            output: resolved_out,
        };

        match preprocess_file(file, &opts) {
            Ok(summary) => summaries.push(summary),
            Err(err) => {
                eprintln!("k2gcode: failed to process '{}': {}", file.display(), err);
                had_error = true;
            }
        }
    }

    if json_output && !summaries.is_empty() {
        let rendered = if summaries.len() == 1 {
            serde_json::to_string(&summaries[0]).map_err(|e| (e.to_string(), 1))?
        } else {
            serde_json::to_string(&summaries).map_err(|e| (e.to_string(), 1))?
        };
        println!("{}", rendered);
    }

    if had_error {
        Err((String::new(), 1))
    } else {
        Ok(())
    }
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err((msg, code)) => {
            if !msg.is_empty() {
                eprintln!("k2gcode: {}", msg);
            }
            ExitCode::from(code)
        }
    }
}

use crate::serial::baud_to_speed;

pub const DEFAULT_PAIRS: &[(&str, &str)] = &[
    ("/dev/ttyGS0", "/dev/ttyS2"),
    ("/dev/ttyGS1", "/dev/ttyS3"),
    ("/dev/ttyGS2", "/dev/ttyS5"),
];
pub const DEFAULT_BAUD: u32 = 230_400;
pub const DEFAULT_STATS_INTERVAL_SECS: u64 = 10;
pub const DEFAULT_WRITE_TIMEOUT_MS: u64 = 200;
pub const DEFAULT_REOPEN_MS: u64 = 500;
pub const DEFAULT_DRAIN_MS: u64 = 300;
pub const HANGUP_EMPTY_READS: u32 = 3;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PairSpec {
    pub gadget: String,
    pub uart: String,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Config {
    pub pairs: Vec<PairSpec>,
    pub baud: u32,
    pub stats_interval_secs: u64,
    pub write_timeout_ms: u64,
    pub reopen_ms: u64,
    pub drain_ms: u64,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ParseOutcome {
    Run(Config),
    Help(String),
    Version(String),
}

impl Default for Config {
    fn default() -> Self {
        Self {
            pairs: DEFAULT_PAIRS
                .iter()
                .map(|(g, u)| PairSpec {
                    gadget: (*g).to_string(),
                    uart: (*u).to_string(),
                })
                .collect(),
            baud: DEFAULT_BAUD,
            stats_interval_secs: DEFAULT_STATS_INTERVAL_SECS,
            write_timeout_ms: DEFAULT_WRITE_TIMEOUT_MS,
            reopen_ms: DEFAULT_REOPEN_MS,
            drain_ms: DEFAULT_DRAIN_MS,
        }
    }
}

pub fn usage_text() -> String {
    format!(
        "usage: k2relay [OPTIONS]\n\
         \n\
         Options:\n\
           --pair <gadget>:<uart>   Link pair (repeatable; overrides defaults)\n\
           --baud <rate>            UART baud rate (default: {DEFAULT_BAUD})\n\
           --stats-interval <secs>  Stats log interval in seconds, 0 disables (default: {DEFAULT_STATS_INTERVAL_SECS})\n\
           --write-timeout-ms <ms>  Per-direction blocked-write timeout (default: {DEFAULT_WRITE_TIMEOUT_MS})\n\
           --reopen-ms <ms>         Gadget reopen retry interval (default: {DEFAULT_REOPEN_MS})\n\
           --drain-ms <ms>          Startup stale-byte drain window (default: {DEFAULT_DRAIN_MS})\n\
           -V, --version            Print version and exit\n\
           -h, --help               Print this help and exit"
    )
}

fn parse_pair(raw: &str) -> Result<PairSpec, String> {
    let Some((gadget, uart)) = raw.split_once(':') else {
        return Err(format!("invalid --pair '{raw}': expected <gadget>:<uart>"));
    };
    if gadget.is_empty() || uart.is_empty() {
        return Err(format!(
            "invalid --pair '{raw}': both gadget and uart paths must be non-empty"
        ));
    }
    Ok(PairSpec {
        gadget: gadget.to_string(),
        uart: uart.to_string(),
    })
}

impl Config {
    pub fn from_args(args: &[String]) -> Result<ParseOutcome, String> {
        let mut cfg = Config::default();
        let mut custom_pairs: Vec<PairSpec> = Vec::new();
        let mut i = 1;

        while i < args.len() {
            let arg = args[i].as_str();
            let (flag, inline_val) = match arg.split_once('=') {
                Some((k, v)) if k.starts_with("--") => (k, Some(v)),
                _ => (arg, None),
            };

            let next_val = |idx: &mut usize, name: &str| -> Result<String, String> {
                if let Some(v) = inline_val {
                    Ok(v.to_string())
                } else {
                    *idx += 1;
                    args.get(*idx)
                        .cloned()
                        .ok_or_else(|| format!("{name} requires a value"))
                }
            };

            match flag {
                "-h" | "--help" => return Ok(ParseOutcome::Help(usage_text())),
                "-V" | "--version" => {
                    return Ok(ParseOutcome::Version(format!(
                        "{} {}",
                        env!("CARGO_PKG_NAME"),
                        env!("CARGO_PKG_VERSION")
                    )));
                }
                "--pair" => {
                    let v = next_val(&mut i, "--pair")?;
                    custom_pairs.push(parse_pair(&v)?);
                }
                "--baud" => {
                    let v = next_val(&mut i, "--baud")?;
                    let baud: u32 = v
                        .parse()
                        .map_err(|_| format!("invalid --baud '{v}': expected integer"))?;
                    if baud_to_speed(baud).is_none() {
                        return Err(format!("unsupported --baud {baud}"));
                    }
                    cfg.baud = baud;
                }
                "--stats-interval" => {
                    let v = next_val(&mut i, "--stats-interval")?;
                    cfg.stats_interval_secs = v
                        .parse()
                        .map_err(|_| format!("invalid --stats-interval '{v}': expected integer"))?;
                }
                "--write-timeout-ms" => {
                    let v = next_val(&mut i, "--write-timeout-ms")?;
                    cfg.write_timeout_ms = v.parse().map_err(|_| {
                        format!("invalid --write-timeout-ms '{v}': expected integer")
                    })?;
                }
                "--reopen-ms" => {
                    let v = next_val(&mut i, "--reopen-ms")?;
                    let ms: u64 = v
                        .parse()
                        .map_err(|_| format!("invalid --reopen-ms '{v}': expected integer"))?;
                    if ms == 0 {
                        return Err("--reopen-ms must be >= 1".to_string());
                    }
                    cfg.reopen_ms = ms;
                }
                "--drain-ms" => {
                    let v = next_val(&mut i, "--drain-ms")?;
                    cfg.drain_ms = v
                        .parse()
                        .map_err(|_| format!("invalid --drain-ms '{v}': expected integer"))?;
                }
                other => return Err(format!("unknown argument: {other}")),
            }
            i += 1;
        }

        if !custom_pairs.is_empty() {
            cfg.pairs = custom_pairs;
        }
        Ok(ParseOutcome::Run(cfg))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn s(items: &[&str]) -> Vec<String> {
        items.iter().map(|v| (*v).to_string()).collect()
    }

    #[test]
    fn defaults_match_k2_ports() {
        let ParseOutcome::Run(cfg) = Config::from_args(&s(&["k2relay"])).unwrap() else {
            panic!("expected Run");
        };
        assert_eq!(cfg.pairs.len(), 3);
        assert_eq!(cfg.pairs[0].gadget, "/dev/ttyGS0");
        assert_eq!(cfg.pairs[0].uart, "/dev/ttyS2");
        assert_eq!(cfg.pairs[1].gadget, "/dev/ttyGS1");
        assert_eq!(cfg.pairs[1].uart, "/dev/ttyS3");
        assert_eq!(cfg.pairs[2].gadget, "/dev/ttyGS2");
        assert_eq!(cfg.pairs[2].uart, "/dev/ttyS5");
        assert_eq!(cfg.baud, 230_400);
        assert_eq!(cfg.stats_interval_secs, 10);
        assert_eq!(cfg.write_timeout_ms, 200);
        assert_eq!(cfg.reopen_ms, 500);
        assert_eq!(cfg.drain_ms, 300);
    }

    #[test]
    fn parses_custom_flags_both_forms() {
        let args = s(&[
            "k2relay",
            "--pair",
            "/dev/pts/1:/dev/pts/2",
            "--pair=/dev/pts/3:/dev/pts/4",
            "--baud",
            "115200",
            "--stats-interval=5",
            "--write-timeout-ms",
            "150",
            "--reopen-ms=250",
            "--drain-ms",
            "0",
        ]);
        let ParseOutcome::Run(cfg) = Config::from_args(&args).unwrap() else {
            panic!("expected Run");
        };
        assert_eq!(cfg.pairs.len(), 2);
        assert_eq!(cfg.pairs[0].gadget, "/dev/pts/1");
        assert_eq!(cfg.pairs[0].uart, "/dev/pts/2");
        assert_eq!(cfg.pairs[1].gadget, "/dev/pts/3");
        assert_eq!(cfg.pairs[1].uart, "/dev/pts/4");
        assert_eq!(cfg.baud, 115_200);
        assert_eq!(cfg.stats_interval_secs, 5);
        assert_eq!(cfg.write_timeout_ms, 150);
        assert_eq!(cfg.reopen_ms, 250);
        assert_eq!(cfg.drain_ms, 0);
    }

    #[test]
    fn rejects_invalid_args() {
        assert!(Config::from_args(&s(&["k2relay", "--pair", "nocolon"])).is_err());
        assert!(Config::from_args(&s(&["k2relay", "--pair", ":/dev/ttyS2"])).is_err());
        assert!(Config::from_args(&s(&["k2relay", "--pair", "/dev/ttyGS0:"])).is_err());
        assert!(Config::from_args(&s(&["k2relay", "--baud", "12345"])).is_err());
        assert!(Config::from_args(&s(&["k2relay", "--reopen-ms", "0"])).is_err());
        assert!(Config::from_args(&s(&["k2relay", "--bogus"])).is_err());
    }

    #[test]
    fn help_and_version_outcomes() {
        assert!(matches!(
            Config::from_args(&s(&["k2relay", "--help"])).unwrap(),
            ParseOutcome::Help(_)
        ));
        assert!(matches!(
            Config::from_args(&s(&["k2relay", "-V"])).unwrap(),
            ParseOutcome::Version(_)
        ));
    }
}

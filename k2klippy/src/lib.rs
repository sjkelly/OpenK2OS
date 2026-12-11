pub mod cli;
pub mod clocksync;
pub mod config;
pub mod gcode;
pub mod k2_cfs_hark;
pub mod k2_drivers;
pub mod mcu;
pub mod motion;
pub mod msgproto;
pub mod reactor;
pub mod template;
pub mod webhooks;

pub fn cli_main_args(args: Vec<String>) -> i32 {
    cli::cli_main_args(args)
}

pub fn cli_main() -> i32 {
    cli_main_args(std::env::args().collect())
}

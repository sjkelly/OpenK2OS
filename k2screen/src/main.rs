fn main() {
    let args: Vec<String> = std::env::args().collect();
    std::process::exit(k2screen::cli_main_args(args));
}

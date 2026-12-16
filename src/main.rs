use resin_msla_slicer::cli::{execute_command, parse_args};
use std::env;
use std::process;

fn main() {
    let args: Vec<String> = env::args().skip(1).collect();
    let cmd = match parse_args(&args) {
        Ok(c) => c,
        Err(err) => {
            eprintln!("Error: {err}");
            process::exit(2);
        }
    };

    if let Err(err) = execute_command(cmd) {
        eprintln!("Error: {err}");
        process::exit(1);
    }
}

//! Kinetic launcher: start the loopback Studio and open the browser.

use kinetic_studio::server::{start, ServerConfig};
use std::process::Command;

fn main() {
    let mut port = 0u16;
    let mut open_browser = true;
    let mut args = std::env::args().skip(1);
    while let Some(argument) = args.next() {
        match argument.as_str() {
            "--port" => match args.next().and_then(|value| value.parse::<u16>().ok()) {
                Some(value) => port = value,
                None => {
                    eprintln!("--port needs a number between 0 and 65535");
                    std::process::exit(2);
                }
            },
            "--no-open" => open_browser = false,
            "--help" | "-h" => {
                println!("Kinetic Studio launcher");
                println!("  --port <n>   loopback port (default: choose a free port)");
                println!("  --no-open    do not open a browser");
                return;
            }
            "--version" | "-V" => {
                println!("kinetic {}", env!("CARGO_PKG_VERSION"));
                return;
            }
            other => {
                eprintln!("unknown option `{}`; try --help", other);
                std::process::exit(2);
            }
        }
    }
    let server = match start(ServerConfig { port }) {
        Ok(server) => server,
        Err(error) => {
            eprintln!("could not start Kinetic Studio: {}", error);
            std::process::exit(1);
        }
    };
    println!("KINETIC_URL={}", server.url());
    println!("Kinetic Studio is running at {}", server.url());
    println!("Press Ctrl+C to stop.");
    if open_browser {
        open_url(server.url());
    }
    loop {
        std::thread::park();
    }
}

fn open_url(url: &str) {
    #[cfg(target_os = "macos")]
    let result = Command::new("open").arg(url).spawn();
    #[cfg(target_os = "windows")]
    let result = Command::new("cmd").args(["/C", "start", "", url]).spawn();
    #[cfg(all(not(target_os = "macos"), not(target_os = "windows")))]
    let result = Command::new("xdg-open").arg(url).spawn();
    if result.is_err() {
        eprintln!("could not open a browser automatically; open the URL above manually");
    }
}

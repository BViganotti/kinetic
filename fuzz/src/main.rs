//! Command-line fuzz campaign runner. This is a development tool, not the
//! product interface.

use kinetic_fuzz::{campaign, random_text_campaign};

fn main() {
    let mut cases = 10_000usize;
    let mut arguments = std::env::args().skip(1);
    while let Some(argument) = arguments.next() {
        if argument == "--cases" {
            match arguments.next().and_then(|value| value.parse().ok()) {
                Some(value) if value > 0 && value <= 1_000_000 => cases = value,
                _ => {
                    eprintln!("--cases needs a count between 1 and 1000000");
                    std::process::exit(2);
                }
            }
        } else {
            eprintln!("usage: kinetic-fuzz [--cases N]");
            std::process::exit(2);
        }
    }
    let scenes = campaign(cases);
    let text = random_text_campaign(cases.min(10_000));
    println!(
        "scene malformation: cases={} rejected={} accepted={} panics={}",
        scenes.cases, scenes.rejected, scenes.accepted, scenes.panics
    );
    if let Some(index) = scenes.first_accepted {
        println!("first accepted scene case: {}", index);
    }
    println!(
        "random text: cases={} rejected={} accepted={} panics={}",
        text.cases, text.rejected, text.accepted, text.panics
    );
    if !scenes.clean() || text.panics != 0 {
        eprintln!("fuzz campaign failed");
        std::process::exit(1);
    }
    println!("fuzz campaign clean");
}

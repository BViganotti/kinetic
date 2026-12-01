//! Benchmark runner. This is a development tool, not the product interface.

use kinetic_bench::run_suite;

fn main() {
    let markdown = std::env::args().any(|argument| argument == "--markdown");
    let results = run_suite();
    if markdown {
        println!("| Workload | Iterations | Total ms | µs/op | ops/s | Note |");
        println!("|---|---:|---:|---:|---:|---|");
        for result in &results {
            println!(
                "| {} | {} | {:.3} | {:.3} | {:.0} | {} |",
                result.name,
                result.iterations,
                result.total_seconds * 1_000.0,
                result.per_operation_micros,
                result.ops_per_second(),
                result.note
            );
        }
    } else {
        println!("Kinetic benchmark suite");
        println!(
            "{:<38} {:>10} {:>12} {:>14} {:>14}",
            "workload", "iterations", "total ms", "us/op", "ops/s"
        );
        println!("{}", "-".repeat(94));
        for result in &results {
            println!(
                "{:<38} {:>10} {:>12.3} {:>14.3} {:>14.0}",
                result.name,
                result.iterations,
                result.total_seconds * 1_000.0,
                result.per_operation_micros,
                result.ops_per_second()
            );
        }
    }
}

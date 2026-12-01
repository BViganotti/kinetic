//! Acceptance: 1,000 malformed scenes fail cleanly and never panic.

use kinetic_fuzz::{campaign, random_text_campaign};

#[test]
fn thousand_malformed_scenes_are_rejected_without_panics() {
    let report = campaign(1_000);
    eprintln!(
        "malformed scenes: cases={} rejected={} accepted={} panics={} first_accepted={:?}",
        report.cases,
        report.rejected,
        report.accepted,
        report.panics,
        report.first_accepted
    );
    assert_eq!(report.cases, 1_000);
    assert_eq!(report.panics, 0, "a malformed input panicked");
    assert_eq!(report.accepted, 0, "a malformed input was accepted");
    assert!(report.clean());
}

#[test]
fn thousand_random_text_inputs_do_not_panic() {
    let report = random_text_campaign(1_000);
    eprintln!(
        "random text: cases={} rejected={} panics={}",
        report.cases, report.rejected, report.panics
    );
    assert_eq!(report.panics, 0);
    assert_eq!(report.cases, 1_000);
}

//! Bounded malformation campaigns for Kinetic scene and JSON parsing.
//!
//! The generated inputs are deterministic and intentionally invalid. A campaign
//! catches panics and counts any input that the scene parser accidentally
//! accepts; the acceptance test requires zero panics and zero accepted cases.

use kinetic_json::parse;
use kinetic_model::rng::Rng;
use kinetic_studio::scene::SceneSpec;
use std::panic::{catch_unwind, AssertUnwindSafe};

/// A summary of a malformation campaign.
#[derive(Clone, Debug, Default)]
pub struct CampaignReport {
    pub cases: usize,
    pub rejected: usize,
    pub accepted: usize,
    pub panics: usize,
    pub first_accepted: Option<usize>,
}

impl CampaignReport {
    pub fn clean(&self) -> bool {
        self.panics == 0 && self.accepted == 0 && self.rejected + self.accepted == self.cases
    }
}

/// Returns a deterministic malformed scene string for the given case index.
pub fn malformed_scene(index: usize) -> String {
    let mut rng = Rng::new(0xbad5_eed + index as u64);
    let base = base_scene();
    match index % 18 {
        0 => {
            // Truncation always removes at least the final closing brace.
            let position = 1 + rng.index(base.len().saturating_sub(2).max(1));
            base[..position.min(base.len().saturating_sub(1))].to_owned()
        }
        1 => format!("{}x", base),
        2 => format!("@{}", base),
        3 => base.replacen('{', "{\"robot\":\"arm6\",", 1),
        4 => base.replacen('"', "", 1),
        5 => base.replacen("\"robot\":\"arm6\"", "\"robot\":\"nope\"", 1),
        6 => base.replacen(
            "\"q\":[0.35,0.55,-1.15,0,0.65,0]",
            "\"q\":[0.35,0.55]",
            1,
        ),
        7 => base.replacen("\"radius\":0.14", "\"radius\":0", 1),
        8 => format!("{}{}", base, "[".repeat(200)),
        9 => base.replacen("\"kind\":\"box\"", "\"kind\":\"cone\"", 1),
        10 => base.replacen("\"q\":", "\"q\":[NaN],\"x\":", 1),
        11 => base.replacen("\"name\":\"crate\"", "\"name\":\"\"", 1),
        12 => "{}".to_owned(),
        13 => "[]".to_owned(),
        14 => String::new(),
        15 => "{\"robot\":\"arm6\",\"goal_q\":[0,0,0],\"q\":[0,0,0,0,0,0]}".to_owned(),
        16 => "{\"robot\":\"arm6\",\"q\":[0,0,0,0,0,0],\"goal_q\":[0,0,0,0,0,0],\"goal_pose\":{\"position\":[0,0,0]}}".to_owned(),
        _ => base.replacen("\"robot\"", "\"robot", 1),
    }
}

/// A valid scene used as the mutation base.
pub fn base_scene() -> String {
    SceneSpec::default_arm().to_json()
}

/// Generates a random ASCII text string, including control characters.
pub fn random_text(index: usize) -> String {
    let mut rng = Rng::new(0x7e57_0000 + index as u64);
    let length = rng.index(256);
    let mut text = String::with_capacity(length);
    for _ in 0..length {
        let byte = rng.range(0.0, 127.0) as u8;
        text.push(byte as char);
    }
    text
}

/// Runs the scene parser over `count` generated malformed scenes.
pub fn campaign(count: usize) -> CampaignReport {
    let mut report = CampaignReport::default();
    for index in 0..count {
        report.cases += 1;
        let text = malformed_scene(index);
        let result = catch_unwind(AssertUnwindSafe(|| SceneSpec::from_json(&text)));
        match result {
            Ok(Ok(_)) => {
                report.accepted += 1;
                if report.first_accepted.is_none() {
                    report.first_accepted = Some(index);
                }
            }
            Ok(Err(_)) => report.rejected += 1,
            Err(_) => {
                report.rejected += 1;
                report.panics += 1;
            }
        }
    }
    report
}

/// Runs the raw JSON parser and scene parser over arbitrary ASCII text.
pub fn random_text_campaign(count: usize) -> CampaignReport {
    let mut report = CampaignReport::default();
    for index in 0..count {
        report.cases += 1;
        let text = random_text(index);
        let result = catch_unwind(AssertUnwindSafe(|| {
            if parse(&text).is_ok() {
                SceneSpec::from_json(&text).is_ok()
            } else {
                false
            }
        }));
        match result {
            Ok(false) => report.rejected += 1,
            Ok(true) => {
                report.accepted += 1;
                if report.first_accepted.is_none() {
                    report.first_accepted = Some(index);
                }
            }
            Err(_) => {
                report.rejected += 1;
                report.panics += 1;
            }
        }
    }
    report
}

/// A compact corpus of static malformed cases used by documentation and tests.
pub fn corpus() -> Vec<String> {
    vec![
        String::new(),
        "null".to_owned(),
        "{}".to_owned(),
        "[]".to_owned(),
        "{\"robot\":\"arm6\"".to_owned(),
        "{\"robot\":\"arm6\",}".to_owned(),
        "{\"robot\":\"arm6\",\"q\":[0,0,0,0,0,0],\"q\":[0,0,0,0,0,0]}".to_owned(),
        "{\"robot\":\"arm6\",\"q\":[0,0,0,0,0,0,0]}".to_owned(),
        "{\"robot\":\"arm6\",\"q\":[0,0,0,0,0,0],\"goal_q\":[0,0,0,0,0,0],\"goal_pose\":{}}".to_owned(),
        "{\"robot\":\"arm6\",\"obstacles\":[{\"shape\":{\"kind\":\"sphere\",\"radius\":-1}}]}".to_owned(),
        "{\"robot\":\"arm6\",\"obstacles\":[{\"shape\":{\"kind\":\"mesh\",\"vertices\":[],\"triangles\":[]}}]}".to_owned(),
        "{\"robot\":\"arm6\",\"planner\":{\"kind\":\"rrt\",\"seed\":-1}}".to_owned(),
        "{\"robot\":\"arm6\",\"planner\":{\"kind\":\"rrt\",\"step_size\":0}}".to_owned(),
        "{\"robot\":\"arm6\",\"q\":[0,0,0,0,0,0],\"goal_q\":[0,99,0,0,0,0]}".to_owned(),
        "{\"robot\":\"arm6\",\"q\":[0,0,0,0,0,0],\"obstacles\":[{\"name\":\"a\",\"shape\":{\"kind\":\"sphere\",\"radius\":0.1}},{\"name\":\"a\",\"shape\":{\"kind\":\"sphere\",\"radius\":0.1}}]}".to_owned(),
        "{\"robot\":\"arm6\",\"q\":[0,0,0,0,0,0],\"obstacles\":[{\"name\":\"a\",\"shape\":{\"kind\":\"capsule\",\"radius\":0.1}}]}".to_owned(),
        "{\"robot\":\"arm6\",\"q\":[0,0,0,0,0,0],\"planner\":{\"kind\":\"prm\",\"samples\":0}}".to_owned(),
        "{\"robot\":\"mobile\",\"q\":[0,0,0,0,0,0],\"goal_q\":[0,0,0,0,0,0],\"planner\":{\"kind\":\"rrt_star\",\"goal_bias\":2}}".to_owned(),
        "{\"robot\":\"arm6\",\"q\":[0,0,0,0,0,0],\"obstacles\":[]} trailing".to_owned(),
        "{\"robot\":\"arm6\",\"q\":[0,0,0,0,0,0],\"goal_q\":[0,0,0,0,0,0]}/*comment*/".to_owned(),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn generated_scenes_are_invalid() {
        for index in 0..180 {
            let text = malformed_scene(index);
            assert!(
                SceneSpec::from_json(&text).is_err(),
                "case {} was accepted: {}",
                index,
                text
            );
        }
    }

    #[test]
    fn campaign_is_clean() {
        let report = campaign(1_000);
        assert!(report.clean(), "{:?}", report);
        assert_eq!(report.cases, 1_000);
        assert_eq!(report.rejected, 1_000);
    }

    #[test]
    fn random_text_never_panics() {
        let report = random_text_campaign(500);
        assert_eq!(report.panics, 0, "{:?}", report);
    }

    #[test]
    fn static_corpus_is_rejected() {
        for case in corpus() {
            assert!(SceneSpec::from_json(&case).is_err(), "accepted {:?}", case);
        }
    }
}

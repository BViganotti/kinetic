//! Acceptance: the software rasterizer emits deterministic, bounded PNGs.

use kinetic_model::rng::Rng;
use kinetic_model::robots;
use kinetic_studio::render::render_png;
use kinetic_studio::scene::{Scenario, SceneSpec};

fn dimensions(png: &[u8]) -> (u32, u32) {
    assert_eq!(&png[..8], &[0x89, b'P', b'N', b'G', 0x0d, 0x0a, 0x1a, 0x0a]);
    (
        u32::from_be_bytes(png[16..20].try_into().expect("width")),
        u32::from_be_bytes(png[20..24].try_into().expect("height")),
    )
}

#[test]
fn twenty_renders_are_valid_and_deterministic() {
    let arm = Scenario::build(SceneSpec::default_arm()).expect("arm");
    let mobile = Scenario::build(SceneSpec::default_mobile()).expect("mobile");
    let mut rng = Rng::new(0x9e_11e7);
    for index in 0..20 {
        let scenario = if index % 2 == 0 { &arm } else { &mobile };
        let mut q = scenario.robot.home();
        for (joint, limit) in scenario.robot.limits().iter().enumerate() {
            let margin = (limit.upper - limit.lower) * 0.15;
            q[joint] = rng.range(limit.lower + margin, limit.upper - margin);
        }
        let width = 160 + (index as u32 % 4) * 32;
        let height = 120 + (index as u32 % 3) * 32;
        let first = render_png(scenario, &q, width, height).expect("render");
        let second = render_png(scenario, &q, width, height).expect("render");
        assert_eq!(first, second);
        assert_eq!(dimensions(&first), (width, height));
        assert!(first.len() > 1_000);
    }
}

#[test]
fn render_rejects_extreme_and_nonfinite_inputs() {
    let scenario = Scenario::build(SceneSpec::default_arm()).expect("scenario");
    assert!(render_png(&scenario, &scenario.spec.q, 1, 1).is_err());
    assert!(render_png(&scenario, &scenario.spec.q, 4096, 100).is_err());
    assert!(render_png(&scenario, &[f64::NAN; 6], 128, 128).is_err());
    assert!(render_png(&scenario, &[0.0; 3], 128, 128).is_err());
    let _ = robots::arm6();
}

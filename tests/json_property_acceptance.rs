//! JSON property tests: writer/parser round-trip and bounded malformed input.

use kinetic_json::{parse, to_string, Json};
use kinetic_model::rng::Rng;

fn random_json(rng: &mut Rng, depth: usize) -> Json {
    let leaf = depth == 0 || rng.chance(0.35);
    if leaf {
        match rng.index(5) {
            0 => Json::Null,
            1 => Json::Bool(rng.chance(0.5)),
            2 => Json::number(rng.range(-1_000.0, 1_000.0)),
            3 => Json::number(rng.range(-1.0, 1.0) * 1e-9),
            _ => Json::string(format!(
                "value {} {} {}",
                rng.index(1000),
                "λ→",
                rng.index(1000)
            )),
        }
    } else if rng.chance(0.5) {
        let count = rng.index(6);
        Json::Array((0..count).map(|_| random_json(rng, depth - 1)).collect())
    } else {
        let count = rng.index(6);
        Json::Object(
            (0..count)
                .map(|index| {
                    (
                        format!("key_{}_{}", depth, index),
                        random_json(rng, depth - 1),
                    )
                })
                .collect(),
        )
    }
}

#[test]
fn five_hundred_generated_values_round_trip() {
    let mut rng = Rng::new(0x5eed_1234);
    for _ in 0..500 {
        let value = random_json(&mut rng, 4);
        let rendered = to_string(&value);
        let reparsed = parse(&rendered).expect("writer output parses");
        assert_eq!(value, reparsed, "rendered {}", rendered);
    }
}

#[test]
fn malformed_json_is_always_an_error_or_a_valid_prefix() {
    let base = "{\"a\":[1,2,3],\"b\":{\"c\":\"text\"},\"d\":true}";
    for cut in 0..base.len() {
        let prefix = &base[..cut];
        let result = parse(prefix);
        if let Ok(value) = result {
            // Any accepted prefix must itself round-trip.
            assert_eq!(parse(&to_string(&value)).expect("round trip"), value);
        }
    }
    let mut rng = Rng::new(15);
    for _ in 0..1_000 {
        let length = rng.index(128);
        let text: String = (0..length)
            .map(|_| (rng.range(0.0, 128.0) as u8) as char)
            .collect();
        let _ = parse(&text);
    }
}

#[test]
fn depth_and_length_limits_are_enforced() {
    let deep = "[".repeat(200) + &"]".repeat(200);
    assert!(parse(&deep).is_err());
    let long = format!("\"{}\"", "a".repeat(2 * 1024 * 1024));
    assert!(parse(&long).is_err());
    let huge_number = "1e99999999";
    assert!(parse(huge_number).is_err());
}

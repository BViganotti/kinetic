# Fuzz campaigns

Kinetic's fuzz harness is part of the workspace, not an external tool:

```sh
cargo run --release -p kinetic-fuzz
cargo run --release -p kinetic-fuzz -- --cases 50000
```

`kinetic-fuzz` builds malformed scene text deterministically, runs it through the
bounded JSON parser and scene validator, and catches panics. A clean campaign
rejects every generated case and records zero panics. The acceptance test uses
1,000 cases per run; the default CLI campaign uses 10,000.

## Corpus

- `corpus/valid_arm.json` — a valid arm demo scene.
- `corpus/valid_mobile.json` — a valid mobile-base demo scene.
- `corpus/malformed.jsonl` — one malformed scene per line.

The in-memory generator covers truncation, trailing garbage, duplicate keys,
bad unicode/numbers, schema mismatches, duplicate obstacles, invalid planner
settings, excessive nesting and unknown robots/planners.

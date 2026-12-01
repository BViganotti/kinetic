# Contributing

Kinetic is intentionally constrained. Contributions must preserve the following
rules:

- Rust stable, Cargo workspace, standard library only.
- No external crates, vendored code, runtime package downloads, CDNs or remote
  assets.
- No CI workflows. Tests run locally.
- No database, CRDT, crash analysis or observability features.
- Every parser, planner, renderer and server loop must have explicit bounds.
- Do not add `unwrap`/`expect` on parsed input; return an error or a conservative
  result.
- Never fabricate a plan, collision result, benchmark or coverage number.

## Workflow

```sh
cargo fmt --all
cargo test --workspace
cargo test --workspace --release
cargo run --release -p kinetic-bench
cargo run --release -p kinetic-fuzz
./scripts/e2e.sh
```

Keep the workspace warning-free:

```sh
cargo build --workspace --release
```

Every commit should build and pass tests. Add tests alongside new modules and
document conservative behavior in `LIMITATIONS.md` rather than hiding it.

## Code style

- Prefer explicit validation over implicit assumptions.
- Use `f64`; reject non-finite values at the boundary.
- Keep deterministic ordering: sorted candidate lists, ordered JSON objects,
  stable tie-breaks.
- Bound every loop that depends on user input.
- Keep public APIs documented with units (meters, radians, seconds).
- Add no filler modules or placeholder behavior.

## Security

Report suspected issues by opening a non-public security advisory on the GitHub
repository or contacting the maintainer. Do not include exploitable details in a
public issue before coordination.

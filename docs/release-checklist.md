# Release checklist

Run from the repository root on a clean checkout.

1. `cargo fmt --all -- --check` — formatting.
2. `cargo build --workspace --release` — zero warnings, all binaries/examples.
3. `cargo test --workspace` — debug tests.
4. `cargo test --workspace --release` — release tests.
5. `make acceptance` — IK, planning, malformed, determinism, trajectory, task,
   collision, JSON and render gates.
6. `cargo run --release -p kinetic-fuzz -- --cases 10000` — fuzz campaign.
7. `make bench` — record `bench/RESULTS.md` numbers on the release host.
8. `make e2e` — Playwright Studio arm + mobile + task flow.
9. `./scripts/coverage.sh` — optional; update `docs/coverage.md`.
10. `make policy` — std-only, no CI, no external assets, no unsafe.
11. `git status` — clean except generated artifacts; `e2e/artifacts/` and
    `kinetic-render.png` are ignored.
12. `git push origin master`; create a `v0.1.0` tag if this is a release.
13. Verify the launcher: `cargo run --release -- --no-open --port 0`, open the
    printed URL, load both demos, plan, play, snapshot, import/export.
14. Confirm `FINAL_REPORT.md` matches the measured numbers.

Definition of done gates are listed in `REQUIREMENTS.md`; the final status is in
`FINAL_REPORT.md`.

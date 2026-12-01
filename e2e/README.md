# Studio end-to-end test

`studio.cjs` drives the real Studio in Chromium through Playwright. It checks
SSE connectivity, joint editing, clearance queries, planning, trajectory
playback, obstacle editing, replanning, pose-goal IK and the software snapshot.

```sh
./scripts/e2e.sh
```

The runner uses a locally installed/cached `playwright` Node package and cached
Chromium headless shell. Nothing is downloaded at test time. If Playwright is
not available, the script exits with a clear message; the Rust acceptance suite
still runs independently.

Artifacts are written to `e2e/artifacts/` and are ignored by git.

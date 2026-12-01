# Studio end-to-end test

`studio.cjs` drives the real Studio in Chromium through Playwright. It checks:

- SSE connectivity and scene loading;
- joint editing and authoritative clearance queries;
- planning, collision validation and trajectory validation;
- playback;
- software PNG snapshot;
- obstacle removal/addition and replanning;
- pose-goal IK;
- the reach task script;
- switching to the mobile robot and planning that scene.

```sh
./scripts/e2e.sh
```

The runner uses a locally installed/cached `playwright` Node package and cached
Chromium headless shell. Nothing is downloaded at test time. If Playwright is
not available, the script exits with a clear message; the Rust acceptance suite
still runs independently.

Artifacts (screenshots) are written to `e2e/artifacts/` and are ignored by git.
Set `KINETIC_BIN` to use a specific launcher binary. Set
`PLAYWRIGHT_CHROMIUM_EXECUTABLE` to use a specific Chromium build.

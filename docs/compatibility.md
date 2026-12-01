# Compatibility

## Toolchain

- Rust stable. The recorded build used `rustc 1.99.1`, edition 2021.
- No nightly features are required for build, tests or the launcher.
- The coverage script uses the stable toolchain's `llvm-tools` component when
  available; coverage is optional and not needed to build or run.
- Cargo workspace with resolver 2.

## Operating systems

| Platform | Support |
|---|---|
| macOS | Tested; browser auto-open uses `open` |
| Linux desktop | Expected; auto-open uses `xdg-open` |
| Windows | Expected; auto-open uses `cmd /C start` |
| Headless | Supported with `--no-open`; no GUI dependency |

The Rust core has no platform-specific file access. Only the browser auto-open
command is conditional. The server binds IPv4 loopback `127.0.0.1`.

## Browsers

The Studio needs:

- Canvas 2D;
- `fetch`, `URLSearchParams`, `URL.createObjectURL`;
- `EventSource` for SSE;
- CSS grid/flex and modern JavaScript (const/let, arrow functions, modules not
  required).

Tested via Playwright with Chromium headless shell. Firefox and WebKit are
expected to work because no Chromium-specific APIs are used, but they are not
part of the recorded e2e gate. There is no Internet Explorer or legacy support.

## Assets

All UI assets are embedded in the Rust binary with `include_str!`. There are no
external fonts, images, scripts, stylesheets or CDNs. System fonts are used.

## Models and files

- Built-in robots only (`arm6`, `mobile`).
- Scene JSON is the interchange format; no URDF/MJCF/ROS bag support.
- No hardware drivers, ROS bridge, database or network service.
- Meshes are triangle surfaces with documented vertex/triangle caps.

## Automation

- `--no-open` suppresses the browser launch.
- `--port 0` chooses a free port; a fixed port is accepted.
- The launcher prints `KINETIC_URL=...` for test harnesses.
- API clients can use `X-Kinetic-Token`; SSE uses `?token=`.

## Out of scope

Mobile touch gestures, screen readers beyond basic labels, high-DPI print,
multi-user sessions, TLS, authentication providers and distributed operation are
not supported in v1.

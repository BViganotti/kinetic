# Security policy

Kinetic binds only to `127.0.0.1`, requires a random per-session token for API
access, embeds all assets, and applies explicit parser, connection, worker and
planner limits. The full threat model and bounds are documented in
[docs/security.md](docs/security.md).

## Reporting

Please report suspected vulnerabilities privately through a GitHub security
advisory for `BViganotti/kinetic` or by contacting the maintainer. Do not publish
exploit details before a fix is available.

## Scope

In scope:

- token bypass or cross-origin request acceptance;
- request smuggling or parser panics from malformed HTTP/JSON;
- unbounded memory/CPU growth from scene, mesh or planner input;
- path traversal or serving files outside the embedded asset set;
- XSS in the embedded Studio.

Out of scope:

- another local process with the same OS user privileges reading the launch URL;
- browser or OS vulnerabilities;
- denial of service by the local user running the tool;
- missing TLS on loopback.

## Supported versions

The `master` branch and the latest tagged release receive security fixes.

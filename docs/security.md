# Security and robustness

Kinetic is a local developer tool, not a network service. It still treats all
input as untrusted because scenes, API requests and assets may be malformed.

## Network exposure

- The listener binds only `127.0.0.1`, never `0.0.0.0`.
- A random 128-bit token is generated at startup from OS-seeded `RandomState`
  hashing and printed in the launcher URL.
- API requests require a constant-time token comparison in the
  `X-Kinetic-Token` header or `?token=` query. SSE uses the query form because
  `EventSource` cannot set headers.
- `GET /api/health` is unauthenticated and exposes only uptime and worker counts.
- Static assets are served without a token; they contain no secrets.
- Each HTTP connection is closed after one response. SSE connections are the
  exception and are counted against the same 32-connection cap.
- At most four planning workers run at once; extra jobs receive 429.
- The job table retains 64 entries and evicts only completed jobs.

## Browser hardening

Responses set:

```
Content-Security-Policy: default-src 'self'; img-src 'self' data: blob:; style-src 'self'; script-src 'self'; connect-src 'self'
X-Content-Type-Options: nosniff
Referrer-Policy: no-referrer
Cache-Control: no-store
```

There are no inline scripts, external fonts, CDNs or runtime downloads. The UI
uses text content for server-provided strings and only uses `innerHTML` for
static option labels created from validated robot names.

## Parser limits

| Surface | Limit |
|---|---|
| JSON input | 4 MiB |
| JSON nesting | 64 |
| JSON string | 1 MiB |
| Array items | 65,536 |
| Object members | 4,096 |
| HTTP headers | 64 KiB, 64 headers |
| HTTP body | 1 MiB |
| Render dimensions | 64–1024 |
| Scene obstacles | 128 |
| Mesh vertices/triangles | 65,536 / 131,072 |
| Robot links/joints | 128 / 255 |
| Robot DOF | 32 |
| Path render points | 2,000 |
| Trajectory samples | 50,000 |
| Planner nodes | 200,000 |

Duplicate JSON keys are rejected. Unicode escapes validate surrogate pairs.
Non-finite numbers are rejected. Percent decoding rejects malformed escapes and
non-UTF-8 results. Chunked transfer encoding is rejected.

## Panic policy

- No `unwrap` on parsed input paths; validation returns errors.
- Array indexing is bounds-checked or guarded by `get`.
- Recursive JSON nesting is bounded before recursion can exhaust the stack.
- Mesh queries have pair budgets.
- Planner loops have iteration/node budgets.
- Scene parsing has depth, size and count limits.
- The fuzz acceptance gate runs 1,000 malformed scenes and 1,000 random texts and
  requires zero panics.

Internal `expect` calls are limited to build-time constants (built-in models and
static limits) and test assertions.

## Known trade-offs

- The token is stored in the browser URL and server memory; it is not rotated.
- No TLS is used because traffic stays on loopback.
- A local process with the same user privileges can read the URL or attach to the
  process. Kinetic is not isolated from a compromised local account.
- The server does not implement rate limiting beyond connection/worker caps.
- The UI has no authentication beyond the launcher token; it is a single-user
  workbench.

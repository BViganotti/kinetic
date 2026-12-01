#!/bin/sh
# Run the Playwright Studio flow using the locally cached Playwright package.
set -eu
cd "$(dirname "$0")/.."

if [ ! -x target/release/kinetic ]; then
  cargo build --release
fi

if [ -z "${NODE_PATH:-}" ]; then
  for candidate in "$HOME"/.npm/_npx/*/node_modules; do
    if [ -d "$candidate/playwright" ]; then
      export NODE_PATH="$candidate"
      break
    fi
  done
fi
if [ -z "${NODE_PATH:-}" ]; then
  echo "playwright package not found; install it or set NODE_PATH to its node_modules" >&2
  exit 2
fi
exec node e2e/studio.cjs "$@"

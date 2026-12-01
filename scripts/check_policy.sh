#!/bin/sh
# Verify the project's hard constraints.
set -eu
cd "$(dirname "$0")/.."

fail() { echo "policy violation: $*" >&2; exit 1; }

if [ -d .github/workflows ]; then
  fail "CI workflows are not allowed"
fi

TREE=$(cargo tree --workspace --offline --prefix none 2>/dev/null) || fail "cargo tree failed"
if printf '%s\n' "$TREE" | grep -Eq 'crates\.io|registry\+'; then
  fail "external crates are present"
fi

if git ls-files | grep -Eq '(^|/)node_modules/|(^|/)target/'; then
  fail "build artifacts are tracked"
fi

if git ls-files '*.rs' '*.toml' | xargs grep -nE '\bunsafe\b' >/dev/null 2>&1; then
  fail "unsafe Rust was found"
fi

if grep -RInE '(src|href)="https?://|@import[[:space:]]+url\(https?://' assets >/dev/null 2>&1; then
  fail "external asset URL in Studio assets"
fi

for file in Cargo.toml crates/*/Cargo.toml bench/Cargo.toml fuzz/Cargo.toml; do
  if grep -Eq '^[a-zA-Z0-9_-]+[[:space:]]*=[[:space:]]*"[^"]+"' "$file"; then
    # Package metadata keys are allowed; a dependency with a bare version is not.
    if sed -n '/^\[dependencies\]/,/^\[/p' "$file" | grep -Eq '^[a-zA-Z0-9_-]+[[:space:]]*=[[:space:]]*"'; then
      fail "version dependency in $file"
    fi
  fi
done

echo "policy check passed: std-only, no CI, no external assets, no unsafe"

#!/bin/sh
# Source-based coverage using the toolchain's LLVM tools.
# This is a development diagnostic, not a correctness gate.
set -eu
cd "$(dirname "$0")/.."

SYSROOT=$(rustc --print sysroot)
HOST=$(rustc -vV | sed -n 's/^host: //p')
TOOLS="$SYSROOT/lib/rustlib/$HOST/bin"
PROFDATA="$TOOLS/llvm-profdata"
COV="$TOOLS/llvm-cov"
if [ ! -x "$PROFDATA" ] || [ ! -x "$COV" ]; then
  echo "llvm-profdata/llvm-cov not found in $TOOLS" >&2
  echo "install the llvm-tools rustup component for this toolchain" >&2
  exit 2
fi

rm -rf target/coverage target/coverage-target
mkdir -p target/coverage
export RUSTFLAGS="${RUSTFLAGS:-} -C instrument-coverage"
export LLVM_PROFILE_FILE="$PWD/target/coverage/kinetic-%m-%p.profraw"
export CARGO_TARGET_DIR="$PWD/target/coverage-target"

cargo test --workspace --release --no-fail-fast

PROFILES=$(find target/coverage -name '*.profraw' -type f | sort)
if [ -z "$PROFILES" ]; then
  echo "no profile data produced" >&2
  exit 1
fi
# shellcheck disable=SC2086
"$PROFDATA" merge --sparse $PROFILES -o target/coverage/kinetic.profdata

# Use the comprehensive Studio unit-test binary as the representative object.
# It links every core crate and all Studio modules. Passing every test binary at
# once confuses LLVM's profile merge for this workspace, so we report one
# representative object with the merged profile.
OBJECT=$(find target/coverage-target/release/deps -maxdepth 1 -type f \
  -name 'kinetic_studio-*' -perm +111 | sort | tail -1)
if [ -z "$OBJECT" ]; then
  echo "no Studio test executable found" >&2
  exit 1
fi

"$COV" report \
  --instr-profile=target/coverage/kinetic.profdata \
  --ignore-filename-regex='(^|/)(target|rustc|library|\.cargo)/' \
  "$OBJECT" | tee target/coverage/summary.txt

# Per-file detail for the workspace source only.
"$COV" show \
  --instr-profile=target/coverage/kinetic.profdata \
  --format=text \
  --ignore-filename-regex='(^|/)(target|rustc|library|\.cargo)/' \
  "$OBJECT" > target/coverage/files.txt
echo "coverage report written to target/coverage/summary.txt and files.txt"

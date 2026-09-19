#!/usr/bin/env bash
# Validate a candidate without uploading anything to the registry.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

allow_dirty=false
case "${1:-}" in
  "") ;;
  --allow-dirty) allow_dirty=true ;;
  *) echo "Usage: $0 [--allow-dirty]" >&2; exit 2 ;;
esac
if [[ $# -gt 1 ]]; then
  echo "Usage: $0 [--allow-dirty]" >&2
  exit 2
fi

cargo fmt --check
cargo clippy --all-targets -- -D warnings
cargo test --all-targets
cargo test --doc
cargo +1.87.0 test --locked --all-targets
RUSTDOCFLAGS="${RUSTDOCFLAGS:-} -D warnings" cargo doc --no-deps
if [[ "$allow_dirty" == true ]]; then
  cargo publish --dry-run --locked --allow-dirty
else
  cargo publish --dry-run --locked
fi

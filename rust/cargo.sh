#!/usr/bin/env bash
set -euo pipefail
rust_project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
rust_repo_dir="$(cd -- "$rust_project_dir/.." && pwd)"
export RUSTUP_HOME="${RUSTUP_HOME:-$HOME/.rustup}"
export CARGO_HOME="${CARGO_HOME:-$HOME/.cargo}"
export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-$rust_repo_dir/build/rust-target}"
export PATH="$CARGO_HOME/bin:$PATH"
cd "$rust_project_dir"
exec cargo "$@"

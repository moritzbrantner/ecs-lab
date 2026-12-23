#!/usr/bin/env bash
set -euo pipefail

# Builds everything GitHub Pages serves, into web/out.
cd "$(dirname "${BASH_SOURCE[0]}")/.."
bash scripts/build-wasm.sh
cd web
bun install --frozen-lockfile
bun run build

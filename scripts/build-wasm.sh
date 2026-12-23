#!/usr/bin/env bash
set -euo pipefail

# Builds the WebAssembly files the site in web/ needs, and records what the physics exports.
cd "$(dirname "${BASH_SOURCE[0]}")/.."

rustup target add wasm32-unknown-unknown
cargo test --locked -p ecs-web-demo
cargo build --locked --release -p ecs-web-demo --target wasm32-unknown-unknown
node scripts/record-rotating-consumers-wasm.mjs \
  target/wasm32-unknown-unknown/release/ecs_web_demo.wasm \
  target/rotating-consumer-wasm-trace.json

if ! command -v wasm-bindgen >/dev/null 2>&1 || ! wasm-bindgen --version | grep -q '0.2.130'; then
  cargo install wasm-bindgen-cli --version 0.2.130 --locked
fi
rm -rf target/tower-wgpu-renderer target/tower-wgpu-bindgen
CARGO_TARGET_DIR=target/tower-wgpu-renderer \
  cargo build \
  --manifest-path experiments/tower-wgpu-renderer/Cargo.toml \
  --locked \
  --release \
  --target wasm32-unknown-unknown
wasm-bindgen \
  target/tower-wgpu-renderer/wasm32-unknown-unknown/release/ecs_tower_wgpu_renderer.wasm \
  --target web \
  --out-dir target/tower-wgpu-bindgen \
  --out-name tower_wgpu_renderer

out=web/public/pkg
rm -rf "$out"
mkdir -p "$out"
cp target/wasm32-unknown-unknown/release/ecs_web_demo.wasm "$out/"
cp target/tower-wgpu-bindgen/tower_wgpu_renderer_bg.wasm "$out/"
# Without the comments of wasm-bindgen, because one of them breaks a rule of the repository checks.
grep -vE '^[[:space:]]*//' target/tower-wgpu-bindgen/tower_wgpu_renderer.js > "$out/tower_wgpu_renderer.js"

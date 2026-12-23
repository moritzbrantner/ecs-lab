# AGENTS.md

## Repository purpose

`ecs-lab` is a scientific/engineering laboratory for ECS storage and query strategies. Optimize for reproducible experiments, correctness parity, and inspectable trade-offs rather than framework ergonomics or public API stability.

## Boundaries

- Do not turn this repository into a general-purpose ECS framework.
- Keep rendering, windowing, game-engine, and UI dependencies out of the Rust workspace. The site in `web/` has its own dependencies; the tower renderer stays a separate crate in `experiments/`.
- Cross-repository dependencies require an explicit reusable-kernel boundary and an immutable revision pin. Prefer the owning low-level crate; do not depend on application/lab repositories merely to reuse their transitive implementation.
- Rapier (`rapier3d`, exact `=` version pin, default features, matching ARPG) is the approved 3D rigid-body authority; `ecs-physics-3d` quantizes its state into integer ECS components (#144).
- The approved physics boundary reuses `geometry-kernels` / `spatial-kernels` from `rust-kernels`; `collision-lab` remains an independent consumer and visualization/teaching repository.
- Shared workloads and observable snapshots are the primary comparison seam. Do not force implementations through a common trait when doing so would distort the implementation being measured.
- A candidate optimization must prove parity with the reference model before benchmark results are treated as meaningful.

## Visualization boundary

- The site in `web/` (Next.js static export, React, `@moritzbrantner/ui`) shows the world workbench, the physics scenes and the storage comparison. The WebAssembly crate `ecs-web-demo` (`crates/web-demo`) drives it. It is an inspection/teaching surface over the lab, not a product UI or a general rendering layer.
- These surfaces follow the shared `ui` conventions (selected in `conventions.json`), especially `PRINCIPLE-009`, `UI-008`, `UI-012`, and `UI-013`.
- Browser code manipulates and inspects the authoritative workload/snapshot model exposed through `ecs-web-demo`; do not create a second ECS or physics state model in presentation code.
- Keep exact experiment parameters available, give each browser gesture one owner, and protect browser-specific interaction geometry that is part of an experiment.
- Use the components and tokens of `@moritzbrantner/ui`. Report gaps there instead of working around them here.
- Existing addresses keep working, including `?webgpu=1` and the former anchors in `web/lib/physics.ts`.

## Validation

Run the narrowest affected checks first, then the repository gate:

```sh
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings
cargo fmt --all -- --check
```

For the site, build the WebAssembly files once, then check and test it in `web/`:

```sh
bash scripts/build-wasm.sh
cd web && bun install && bun run check && bun run test:browser
```

Before classifying a failure as a source regression, verify the declared environment with `coding-tooling environment verify --json` when the tooling checkout is available.

Deterministic gates do not retry until green. Hardware/profiler-dependent evidence belongs in an explicitly non-blocking performance/canary path.

## Repository knowledge

- Keep the concise domain vocabulary in `CONTEXT.md`.
- Put durable experiment notes under `docs/experiments/` only when an experiment exists.
- Use `docs/adr/` only for consequential decisions that are expensive to reverse.
- Keep TODOs actionable: `TODO: <action>` or `TODO(#123): <action>`.

## Shared conventions

`conventions.json` selects this repository's modules from
[`coding-agent-conventions`](https://github.com/moritzbrantner/coding-agent-conventions).
No copy is kept here: read the current rules that cover your change at the source,
or list them with `coding-tooling conventions resolve`. This file wins where they
conflict.

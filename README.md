# ecs-lab

A focused Rust laboratory for comparing entity-component-system storage models with deterministic workloads, differential correctness tests, and controlled benchmarks.

## Scope

`ecs-lab` is an experiment harness, not an ECS framework. Implementations are compared through shared workloads and observable state rather than forced behind a single performance-sensitive trait.

The storage horizon covers a reference model, a sparse-set world, a cached-query sparse world, and an archetype-table world. The cached-sparse candidate keeps independent sparse component stores but retains the Position+Velocity query and its dense indices, trading structural cache maintenance for lower iteration work. The archetype candidate groups entities by component shape so Position+Velocity integration walks contiguous columns without a per-row component lookup; structural component changes instead pay explicit table-move costs. Deterministic evidence records both useful work and logical retained index entries/slots/rows outside timed repetitions; those footprint counters intentionally describe data-structure shape rather than allocator-specific bytes or capacity. Sparse-set and cached-query indices allocate deterministic 256-slot pages only for entity-id ranges that are present, so a distant entity id does not force allocation up to the numeric high-water mark. Cross-repository reuse is deliberately explicit and pinned: low-level geometry/spatial kernels come from `rust-kernels`, while 3D rigid-body simulation comes from Rapier (`rapier3d`). Application and teaching repositories such as `collision-lab` remain independent consumers rather than implementation dependencies.

## Physics workloads

`ecs-workload::Position` and `Velocity` are three-axis ECS components. Their existing two-argument constructors remain source-compatible and place values on the `z = 0` plane; `new3(...)` opts into depth. All storage candidates integrate X/Y/Z through the same workload semantics and are parity-checked against the reference model.

`ecs-physics` remains the deterministic 2D solver that generates the storage benchmark workloads and backs the invariant suite. `ecs-physics-3d` uses Rapier (`rapier3d =0.36.1`, default features) as the 3D rigid-body authority and quantizes its state every frame into integer ECS components and `SetPosition`/`SetVelocity` operations.

The 3D crate owns `BouncingRoom3dScenario`: 48 spinning dynamic boxes with varied footprints, masses, materials, and three-axis velocities inside six fixed slabs (floor, ceiling, ±X and ±Z walls). Replaying its quantized operations keeps every storage in exact lockstep. The playground, trebuchet tower, dice and material traces are Rapier scenes checked with tolerance-based physical-quality bounds and same-machine replay; see [physics workloads](docs/experiments/physics.md).

## Interactive Pages demo and WebGPU

[moritzbrantner.github.io/ecs-lab](https://moritzbrantner.github.io/ecs-lab/) is built from `web/` and has three pages:

- **World** edits the components of up to 24 entities. Rust computes every step and reports which entities overlap.
- **Physics** (`/physics/?scene=tower&step=120`) replays four Rapier simulations: the dense `BouncingRoom3dScenario`, a tower, a die and six materials. Every frame shown is a Rust step at 60 Hz.
- **Benchmarks** (`/benchmarks/`) compares the counted work of the four storages, from the committed `.performance/storage-ratchet.tsv` or for a workload of your own. The page can repeat every committed count in the browser.

JavaScript owns only interaction state and visualization. Camera input never reaches the physics engine.

WebGPU has two separate roles. It draws the scenes, with a Canvas 2D fallback, and with `?webgpu=1` a compute shader repeats the all-pairs overlap test on the exact Rust bounds. That result is accepted only when its pair bitset matches Rust word for word. Neither path owns physics response, contact-set iteration, or time-of-impact decisions.

The deterministic `falling-boxes` and material `BouncingRoomScenario` fixtures run through reference, sparse-set, cached-sparse, and archetype-table storage before timing, so the storage candidates also prove parity under physics-generated mutations. See `docs/experiments/physics.md` for the solver, compatibility, collision, and compute ownership contracts.

## Development

```sh
bash scripts/codex-environment.sh setup
cargo test --workspace
cargo clippy --workspace --all-targets -- -D warnings
cargo fmt --all -- --check
```

Work on the site with `bash scripts/build-wasm.sh`, then `bun install` and `bun run dev` in `web/`. `bun run check` and `bun run test:browser` are its checks.

Run the named benchmark suite with:

```sh
bash scripts/benchmark.sh smoke
bash scripts/benchmark.sh full
```

`coding-tooling` is the canonical semantic validation interface in CI. See `AGENTS.md` and `CONTEXT.md` for repository-specific boundaries.

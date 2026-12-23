//! Random operations, valid or not, must leave every storage with the same world.
use ecs_archetype::ArchetypeWorld;
use ecs_cached_sparse::CachedSparseWorld;
use ecs_reference::ReferenceWorld;
use ecs_sparse_set::SparseWorld;
use ecs_workload::{EntityId, Operation, Position, Velocity};
use proptest::{
    prelude::*,
    test_runner::{Config, RngSeed, TestCaseError, TestRunner},
};

/// Few entities, so that operations meet, but on both sides of index pages and at the ends.
const IDS: [u32; 8] = [0, 1, 2, 255, 256, 257, 70_000, u32::MAX];

fn operation() -> impl Strategy<Value = Operation> {
    let id = prop::sample::select(&IDS[..]).prop_map(EntityId);
    let position = (-9_i64..9, -9_i64..9, -9_i64..9).prop_map(|(x, y, z)| Position::new3(x, y, z));
    let velocity = (-4_i32..4, -4_i32..4, -4_i32..4).prop_map(|(x, y, z)| Velocity::new3(x, y, z));
    prop_oneof![
        4 => id.clone().prop_map(Operation::Spawn),
        2 => id.clone().prop_map(Operation::Despawn),
        4 => (id.clone(), position).prop_map(|(id, position)| Operation::SetPosition(id, position)),
        2 => id.clone().prop_map(Operation::RemovePosition),
        4 => (id.clone(), velocity).prop_map(|(id, velocity)| Operation::SetVelocity(id, velocity)),
        2 => id.prop_map(Operation::RemoveVelocity),
        3 => (0..4).prop_map(|ticks| Operation::Integrate { ticks }),
    ]
}

macro_rules! check {
    ($world:expr, $expected:expr, $snapshot:expr, $useful:expr, $operation:expr) => {{
        let predicted = $world.operation_work($operation);
        let measured = $world.apply_measured($operation);
        prop_assert_eq!(measured.map(drop), $expected.map(drop), "{:?}", $operation);
        prop_assert_eq!(&$world.snapshot(), &$snapshot, "{:?}", $operation);
        prop_assert_eq!(predicted.integrated_entities, $useful, "{:?}", $operation);
    }};
}

#[test]
fn every_storage_ends_each_operation_with_the_same_world() {
    let config = Config {
        cases: 1_000,
        rng_seed: RngSeed::Fixed(20_261_223),
        ..Config::with_source_file(file!())
    };
    let operations = prop::collection::vec(operation(), 1..60);
    TestRunner::new(config)
        .run(&operations, |operations| {
            let mut reference = ReferenceWorld::new();
            let mut sparse = SparseWorld::new();
            let mut cached = CachedSparseWorld::new();
            let mut archetype = ArchetypeWorld::new();
            for operation in operations {
                let useful = reference.operation_work(operation).integrated_entities;
                let expected = reference.apply_measured(operation);
                let snapshot = reference.snapshot();
                check!(sparse, expected, snapshot, useful, operation);
                check!(cached, expected, snapshot, useful, operation);
                check!(archetype, expected, snapshot, useful, operation);
            }
            // An empty world keeps no index pages, however far apart its entities were.
            for id in IDS.map(EntityId) {
                let _ = sparse.apply(Operation::Despawn(id));
                let _ = cached.apply(Operation::Despawn(id));
            }
            prop_assert_eq!(sparse.index_stats().component_index_slots, 0);
            prop_assert_eq!(cached.index_stats().component_index_slots, 0);
            prop_assert_eq!(cached.index_stats().query_index_slots, 0);
            Ok::<(), TestCaseError>(())
        })
        .unwrap_or_else(|failure| panic!("{failure}"));
}

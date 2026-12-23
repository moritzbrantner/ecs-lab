//! Fixed storage workloads and the exact work each storage does for them.
use ecs_archetype::ArchetypeWorld;
use ecs_cached_sparse::CachedSparseWorld;
use ecs_reference::ReferenceWorld;
use ecs_sparse_set::SparseWorld;
use ecs_workload::{
    EntityId, Operation, Position, SnapshotWorkStats, StorageIndexStats, StorageWorkStats,
    Velocity, Workload, WorldSnapshot,
};

const SEED: u32 = 0xC0DE_4D1D;
const ROUNDS: u32 = 8;

pub const IMPLEMENTATIONS: [&str; 4] = [
    "reference",
    "sparse-set",
    "cached-sparse",
    "archetype-table",
];

/// Names of [`Evidence::counters`], as in the header of the committed budgets.
pub const COUNTERS: [&str; 15] = [
    "operations",
    "integrated_entities",
    "live_entities",
    "integration_rows_scanned",
    "component_lookups",
    "structural_table_transitions",
    "query_cache_updates",
    "snapshot_slots_scanned",
    "snapshot_entities_materialized",
    "entity_index_entries",
    "component_index_slots",
    "query_index_slots",
    "query_rows",
    "peak_component_index_slots",
    "peak_query_index_slots",
];

/// A fixed workload with the useful work and final population it must produce.
pub struct Fixture {
    pub name: &'static str,
    pub workload: Workload,
    useful: u64,
    live: usize,
}

/// What one storage did for a workload, and the world it ended with.
#[derive(Debug, PartialEq)]
pub struct Evidence {
    pub snapshot: WorldSnapshot,
    operations: usize,
    work: StorageWorkStats,
    projection: SnapshotWorkStats,
    index: StorageIndexStats,
    peak_component_slots: u64,
    peak_query_slots: u64,
}

impl Evidence {
    /// The counts in the order of [`COUNTERS`].
    #[must_use]
    pub fn counters(&self) -> [u64; COUNTERS.len()] {
        let count = |value: usize| u64::try_from(value).unwrap_or(u64::MAX);
        [
            count(self.operations),
            self.work.integrated_entities,
            count(self.snapshot.entities().len()),
            self.work.integration_rows_scanned,
            self.work.component_lookups,
            self.work.structural_table_transitions,
            self.work.query_cache_updates,
            self.projection.slots_scanned,
            self.projection.entities_materialized,
            self.index.entity_index_entries,
            self.index.component_index_slots,
            self.index.query_index_slots,
            self.index.query_rows,
            self.peak_component_slots,
            self.peak_query_slots,
        ]
    }
}

// Concrete expansion deliberately avoids imposing a common dispatch trait on storage hot paths.
macro_rules! backend {
    ($capture:ident, $replay:ident, $world:ty) => {
        fn $capture(workload: &Workload) -> Evidence {
            let mut world = <$world>::new();
            let mut work = StorageWorkStats::default();
            let mut peak_component_slots = 0;
            let mut peak_query_slots = 0;
            for &operation in workload.operations() {
                work.accumulate(world.operation_work(operation));
                assert_eq!(world.apply(operation), Ok(()));
                let index = world.index_stats();
                peak_component_slots = peak_component_slots.max(index.component_index_slots);
                peak_query_slots = peak_query_slots.max(index.query_index_slots);
            }
            let (snapshot, projection) = world.snapshot_with_stats();
            Evidence {
                snapshot,
                operations: workload.operations().len(),
                work,
                projection,
                index: world.index_stats(),
                peak_component_slots,
                peak_query_slots,
            }
        }

        fn $replay(workload: &Workload) -> WorldSnapshot {
            let mut world = <$world>::new();
            assert_eq!(world.replay(workload), Ok(()));
            world.snapshot()
        }
    };
}

backend!(reference_evidence, reference_replay, ReferenceWorld);
backend!(sparse_evidence, sparse_replay, SparseWorld);
backend!(cached_evidence, cached_replay, CachedSparseWorld);
backend!(archetype_evidence, archetype_replay, ArchetypeWorld);

/// Replays a workload and returns the final world, in the order of [`IMPLEMENTATIONS`].
pub const REPLAYS: [fn(&Workload) -> WorldSnapshot; 4] = [
    reference_replay,
    sparse_replay,
    cached_replay,
    archetype_replay,
];

/// Counts the work of every storage, in the order of [`IMPLEMENTATIONS`].
///
/// # Panics
///
/// Panics when the workload contains an operation a storage rejects.
#[must_use]
pub fn capture(workload: &Workload) -> [Evidence; 4] {
    [
        reference_evidence(workload),
        sparse_evidence(workload),
        cached_evidence(workload),
        archetype_evidence(workload),
    ]
}

/// The workloads behind `.performance/storage-ratchet.tsv`.
#[must_use]
pub fn fixtures() -> Vec<Fixture> {
    let mut fixtures = Vec::new();
    for (name, count, stride) in [
        ("dense-128", 128_u32, 1_u32),
        ("dense-1024", 1_024, 1),
        ("quarter-1024", 1_024, 4),
        ("sparse-1024", 1_024, 64),
        ("no-match-1024", 1_024, 0),
        ("empty", 0, 1),
    ] {
        let participants = if stride == 0 {
            0
        } else {
            count.div_ceil(stride)
        };
        fixtures.push(Fixture {
            name,
            workload: Workload::mixed_motion_scenario(SEED, count, ROUNDS, stride),
            useful: u64::from(participants) * u64::from(ROUNDS),
            live: usize::try_from(count).unwrap_or(usize::MAX),
        });
    }
    fixtures.push(Fixture {
        name: "churn-128",
        workload: Workload::component_churn_scenario(SEED, 128, ROUNDS),
        useful: 128 * u64::from(ROUNDS),
        live: 128,
    });
    fixtures.push(Fixture {
        name: "distant-live",
        workload: distant_workload(false),
        useful: 12,
        live: 6,
    });
    fixtures.push(Fixture {
        name: "distant-reclaimed",
        workload: distant_workload(true),
        useful: 12,
        live: 0,
    });
    fixtures
}

fn distant_workload(reclaim: bool) -> Workload {
    // Four pages, including adjacent entries at both a page boundary and the u32 ceiling.
    let ids = [0, 255, 256, 65_536, u32::MAX - 1, u32::MAX].map(EntityId);
    let mut operations = Vec::new();
    for id in ids {
        operations.extend([
            Operation::Spawn(id),
            Operation::SetPosition(id, Position::new3(i64::from(id.0), 2, -3)),
            Operation::SetVelocity(id, Velocity::new3(1, -2, 3)),
        ]);
    }
    operations.push(Operation::Integrate { ticks: 2 });
    // Non-tail component removals force dense-index and retained-query repairs.
    operations.extend([
        Operation::RemovePosition(ids[1]),
        Operation::SetPosition(ids[1], Position::new3(4, 5, 6)),
        Operation::RemoveVelocity(ids[2]),
        Operation::SetVelocity(ids[2], Velocity::new3(3, 2, 1)),
        Operation::Integrate { ticks: 3 },
    ]);
    if reclaim {
        for index in [1, 4, 0, 3, 2, 5] {
            operations.push(Operation::Despawn(ids[index]));
        }
        operations.push(Operation::Integrate { ticks: 1 });
    }
    Workload::new(operations)
}

/// Counts the work of every storage and checks that all end with the same expected world.
///
/// # Panics
///
/// Panics when a storage disagrees with the reference or with the fixture.
#[must_use]
pub fn verify(fixture: &Fixture) -> [Evidence; 4] {
    let evidence = capture(&fixture.workload);
    for result in &evidence {
        assert_eq!(
            result.snapshot, evidence[0].snapshot,
            "{} parity",
            fixture.name
        );
        assert_eq!(
            result.work.integrated_entities, fixture.useful,
            "{} useful work",
            fixture.name
        );
        assert_eq!(
            result.snapshot.entities().len(),
            fixture.live,
            "{} live entities",
            fixture.name
        );
    }
    evidence
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fixture_matrix_is_deterministic_and_proves_parity() {
        let cases = fixtures();
        assert_eq!(cases.len(), 9);
        for case in cases {
            assert_eq!(verify(&case), verify(&case), "{} repeatability", case.name);
        }
    }

    #[test]
    fn distant_lifecycle_preserves_each_intermediate_snapshot() {
        let mut reference = ReferenceWorld::new();
        let mut sparse = SparseWorld::new();
        let mut cached = CachedSparseWorld::new();
        let mut archetype = ArchetypeWorld::new();
        // Replay twice in the same worlds: released pages and recycled IDs must remain usable.
        for _ in 0..2 {
            for &operation in distant_workload(true).operations() {
                assert_eq!(reference.apply(operation), Ok(()));
                assert_eq!(sparse.apply(operation), Ok(()));
                assert_eq!(cached.apply(operation), Ok(()));
                assert_eq!(archetype.apply(operation), Ok(()));
                let expected = reference.snapshot();
                assert_eq!(sparse.snapshot(), expected, "{operation:?}");
                assert_eq!(cached.snapshot(), expected, "{operation:?}");
                assert_eq!(archetype.snapshot(), expected, "{operation:?}");
            }
            assert_eq!(sparse.index_stats().component_index_slots, 0);
            assert_eq!(cached.index_stats().component_index_slots, 0);
            assert_eq!(cached.index_stats().query_index_slots, 0);
            assert_eq!(cached.index_stats().query_rows, 0);
        }
    }
}

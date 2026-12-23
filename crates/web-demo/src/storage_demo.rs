//! Runs one workload through all four storages and exposes what each had to do.
use std::sync::Mutex;

use ecs_storage_matrix::{COUNTERS, IMPLEMENTATIONS, capture, fixtures};
use ecs_workload::Workload;

const MAX_ENTITIES: u32 = 4_096;
const MAX_ROUNDS: u32 = 64;
const SEED: u32 = 0xC0DE_4D1D;

type Counts = [[u64; COUNTERS.len()]; IMPLEMENTATIONS.len()];

static LAST_RUN: Mutex<Option<Counts>> = Mutex::new(None);

/// Keeps the counts only if every storage ended with the world of the reference.
fn run(workload: &Workload) -> u32 {
    let evidence = capture(workload);
    let same = evidence
        .iter()
        .all(|result| result.snapshot == evidence[0].snapshot);
    let counts = same.then(|| evidence.map(|result| result.counters()));
    LAST_RUN.lock().map_or(0, |mut last| {
        *last = counts;
        u32::from(same)
    })
}

/// Number of fixed workloads behind the committed budgets.
#[unsafe(no_mangle)]
pub extern "C" fn storage_demo_fixture_count() -> u32 {
    u32::try_from(fixtures().len()).unwrap_or(0)
}

/// Runs one of the fixed workloads. Returns 1 when all storages agree.
#[unsafe(no_mangle)]
pub extern "C" fn storage_demo_run_fixture(index: u32) -> u32 {
    fixtures()
        .get(index as usize)
        .map_or(0, |fixture| run(&fixture.workload))
}

/// Runs `rounds` of movement over `entities`, where every `stride`-th entity moves and 0 means
/// none. Returns 1 when all storages agree, 0 for numbers out of range.
#[unsafe(no_mangle)]
pub extern "C" fn storage_demo_run_motion(entities: u32, rounds: u32, stride: u32) -> u32 {
    if entities > MAX_ENTITIES || rounds > MAX_ROUNDS {
        return 0;
    }
    run(&Workload::mixed_motion_scenario(
        SEED, entities, rounds, stride,
    ))
}

/// Like the movement, but in every round half of the entities lose a component and get it back.
#[unsafe(no_mangle)]
pub extern "C" fn storage_demo_run_churn(entities: u32, rounds: u32) -> u32 {
    if entities > MAX_ENTITIES || rounds > MAX_ROUNDS {
        return 0;
    }
    run(&Workload::component_churn_scenario(SEED, entities, rounds))
}

/// One count of the last run, or -1 without one.
#[unsafe(no_mangle)]
#[allow(clippy::cast_precision_loss)]
pub extern "C" fn storage_demo_count(implementation: u32, counter: u32) -> f64 {
    LAST_RUN
        .lock()
        .ok()
        .and_then(|last| {
            last.as_ref()?
                .get(implementation as usize)?
                .get(counter as usize)
                .copied()
        })
        .map_or(-1.0, |value| value as f64)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_run_reports_counts_and_rejects_large_worlds() {
        assert_eq!(storage_demo_fixture_count(), 9);
        assert_eq!(storage_demo_run_fixture(0), 1);
        assert!((storage_demo_count(1, 4) - 1_024.0).abs() < f64::EPSILON);
        assert!((storage_demo_count(4, 0) + 1.0).abs() < f64::EPSILON);
        assert_eq!(storage_demo_run_fixture(9), 0);
        assert_eq!(storage_demo_run_motion(MAX_ENTITIES + 1, 1, 1), 0);
        assert_eq!(storage_demo_run_churn(1, MAX_ROUNDS + 1), 0);
    }
}

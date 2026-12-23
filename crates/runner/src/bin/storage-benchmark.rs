//! Fixed storage experiments. Probes and correctness checks never enter timed repetitions.
use std::{fmt::Write, hint::black_box, time::Instant};

use ecs_storage_matrix::{COUNTERS, Evidence, Fixture, IMPLEMENTATIONS, REPLAYS, fixtures, verify};
use ecs_workload::{Workload, WorldSnapshot};

fn emit(fixture: &Fixture, implementation: &str, evidence: &Evidence) {
    let mut line = format!(
        "storage_work scenario={} implementation={implementation}",
        fixture.name
    );
    for (name, value) in COUNTERS.iter().zip(evidence.counters()) {
        let _ = write!(line, " {name}={value}");
    }
    println!("{line}");
}

fn measure(
    fixture: &Fixture,
    implementation: &str,
    replay: fn(&Workload) -> WorldSnapshot,
    environment_fingerprint: &str,
) {
    // Workload construction, evidence, and parity are excluded. World construction, replay,
    // final canonical snapshot and teardown are included consistently for every backend.
    drop(black_box(replay(black_box(&fixture.workload))));
    let mut samples = [0_u128; 7];
    for sample in &mut samples {
        let start = Instant::now();
        drop(black_box(replay(black_box(&fixture.workload))));
        *sample = start.elapsed().as_nanos();
    }
    samples.sort_unstable();
    println!(
        "storage_timing scenario={} implementation={implementation} samples=7 median_ns={} min_ns={} max_ns={} advisory=true environment_fingerprint={environment_fingerprint}",
        fixture.name, samples[3], samples[0], samples[6],
    );
}

fn parse_args(args: &[String]) -> Result<(bool, &str), String> {
    match args {
        [] => Ok((false, "unverified")),
        [mode] if mode == "--bench" => Ok((true, "unverified")),
        [mode, environment_fingerprint] if mode == "--bench" => {
            Ok((true, environment_fingerprint.as_str()))
        }
        _ => Err("usage: storage-benchmark [--bench [environment-fingerprint]]".to_owned()),
    }
}

fn main() -> Result<(), String> {
    let args: Vec<_> = std::env::args().skip(1).collect();
    let (timed, environment_fingerprint) = parse_args(&args)?;
    for fixture in fixtures() {
        let evidence = verify(&fixture);
        for (implementation, result) in IMPLEMENTATIONS.into_iter().zip(&evidence) {
            emit(&fixture, implementation, result);
        }
        if timed {
            for (implementation, replay) in IMPLEMENTATIONS.into_iter().zip(REPLAYS) {
                measure(&fixture, implementation, replay, environment_fingerprint);
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn benchmark_arguments_preserve_environment_identity_and_reject_trailing_values() {
        assert_eq!(parse_args(&[]), Ok((false, "unverified")));
        assert_eq!(
            parse_args(&["--bench".to_owned()]),
            Ok((true, "unverified"))
        );
        assert_eq!(
            parse_args(&["--bench".to_owned(), "env-v1:sha256:test".to_owned()]),
            Ok((true, "env-v1:sha256:test"))
        );
        assert!(parse_args(&["--bench".to_owned(), "env".to_owned(), "extra".to_owned()]).is_err());
    }
}

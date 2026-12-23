#!/usr/bin/env python3
"""Writes the counted storage work as Performance Evidence, one document per workload and storage."""
from __future__ import annotations

import argparse
import hashlib
import json
import platform
import subprocess
from pathlib import Path

from storage_ratchet import Rows, parse_evidence

ROOT = Path(__file__).resolve().parent.parent
WORKLOADS = ROOT / "crates/storage-matrix/src/lib.rs"
# The work every storage has to deliver. All other counters are what it does on the way.
USEFUL = ("operations", "integrated_entities", "live_entities", "snapshot_entities_materialized")


def sha256(text: str) -> str:
    return f"sha256:{hashlib.sha256(text.encode()).hexdigest()}"


def output(*command: str) -> str:
    return subprocess.run(command, cwd=ROOT, check=True, capture_output=True, text=True).stdout.strip()


def documents(rows: Rows) -> dict[str, dict]:
    source = {
        "repository": "https://github.com/moritzbrantner/ecs-lab",
        "revision": output("git", "rev-parse", "HEAD"),
        "dirty": output("git", "status", "--porcelain") != "",
    }
    environment = {
        "fingerprint": sha256(f"{platform.system()} {platform.machine()} {output('rustc', '--version')}"),
        "collector": {"name": "ecs-storage-benchmark", "version": "1.0.0"},
    }
    workloads = WORKLOADS.read_text(encoding="utf-8")

    def counters(values: dict[str, int], useful: bool) -> list[dict]:
        return [
            {"name": f"storage.{name}", "value": value, "unit": "count", "measurement_type": "counter"}
            for name, value in values.items()
            if (name in USEFUL) == useful
        ]

    return {
        f"{workload}-{storage}": {
            "schema_version": "1.0.0",
            "scenario": {
                "id": f"ecs-lab/{workload}/{storage}",
                "workload": {"id": workload, "hash": sha256(f"{workload}\n{workloads}")},
            },
            "source": source,
            "environment": environment,
            "measurements": {
                "useful_work": counters(values, True),
                "induced_work": counters(values, False),
                "outcomes": [],
            },
        }
        for (workload, storage), values in rows.items()
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--evidence", type=Path, required=True, help="Output of storage-benchmark")
    parser.add_argument("--output", type=Path, required=True, help="Directory for the documents")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    for name, document in documents(parse_evidence(args.evidence.read_text(encoding="utf-8"))).items():
        (args.output / f"{name}.json").write_text(json.dumps(document, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()

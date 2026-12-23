import type { Rust } from "./rust";

/** In the order of `IMPLEMENTATIONS` in crates/storage-matrix. */
export const storages = [
  {
    id: "reference",
    label: "Ordered map",
    description:
      "One sorted map from entity to components. Simple, so the others are checked against it.",
    source: "crates/reference/src/lib.rs",
  },
  {
    id: "sparse-set",
    label: "Sparse set",
    description: "A packed list per component, and an index from entity to place in the list.",
    source: "crates/sparse-set/src/lib.rs",
  },
  {
    id: "cached-sparse",
    label: "Sparse set with stored query",
    description: "Also keeps a list of the entities that have both position and velocity.",
    source: "crates/cached-sparse/src/lib.rs",
  },
  {
    id: "archetype-table",
    label: "Archetype table",
    description: "Entities with the same kinds of components share one table.",
    source: "crates/archetype/src/lib.rs",
  },
] as const;

/** In the order of `COUNTERS` in crates/storage-matrix. */
export const counters = [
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
] as const;

export type Counter = (typeof counters)[number];
/** What one storage did for a workload. */
export type Counts = Record<Counter, number>;

/** The counts in which the storages differ. */
export const charts: { counter: Counter; label: string }[] = [
  { counter: "integration_rows_scanned", label: "Entities visited to move them" },
  { counter: "component_lookups", label: "Lookups of a second component" },
  { counter: "structural_table_transitions", label: "Moves into another table" },
  { counter: "query_cache_updates", label: "Updates of the stored query" },
  { counter: "peak_component_index_slots", label: "Largest component index, in places" },
  { counter: "peak_query_index_slots", label: "Largest query index, in places" },
];

/** In the order of `fixtures` in crates/storage-matrix. */
export const workloads = [
  { id: "dense-128", label: "128 entities, all moving" },
  { id: "dense-1024", label: "1,024 entities, all moving" },
  { id: "quarter-1024", label: "1,024 entities, every 4th moving" },
  { id: "sparse-1024", label: "1,024 entities, every 64th moving" },
  { id: "no-match-1024", label: "1,024 entities, none moving" },
  { id: "empty", label: "No entities" },
  { id: "churn-128", label: "128 entities that lose and regain components" },
  { id: "distant-live", label: "6 entities with numbers far apart" },
  { id: "distant-reclaimed", label: "6 distant entities, removed at the end" },
] as const;

/** Committed counts of every storage, by workload. */
export type Committed = Record<string, Counts[]>;

/** Reads `.performance/storage-ratchet.tsv`. */
export function parseCommitted(text: string): Committed {
  const [header, ...lines] = text
    .trim()
    .split("\n")
    .map((line) => line.split("\t"));
  const rows = lines.map((cells) =>
    Object.fromEntries(header!.map((name, at) => [name, cells[at]!])),
  );
  return Object.fromEntries(
    workloads.map(({ id }) => [
      id,
      storages.map((storage) => {
        const row = rows.find(
          ({ scenario, implementation }) => scenario === id && implementation === storage.id,
        );
        if (!row) throw new Error(`No committed counts for ${id} in ${storage.id}.`);
        return Object.fromEntries(counters.map((name) => [name, Number(row[name])])) as Counts;
      }),
    ]),
  );
}

function lastCounts(rust: Rust): Counts[] {
  return storages.map(
    (_, storage) =>
      Object.fromEntries(
        counters.map((name, counter) => [name, rust.storage_demo_count(storage, counter)]),
      ) as Counts,
  );
}

const disagree = () => new Error("The storages ended with different worlds.");

export function countWorkload(rust: Rust, index: number): Counts[] {
  if (rust.storage_demo_run_fixture(index) !== 1) throw disagree();
  return lastCounts(rust);
}

export type Own = { churn: boolean; entities: number; rounds: number; every: number };

/** Movement of every nth entity, or of all while components come and go. */
export function countOwn(rust: Rust, { churn, entities, rounds, every }: Own): Counts[] {
  const same = churn
    ? rust.storage_demo_run_churn(entities, rounds)
    : rust.storage_demo_run_motion(entities, rounds, every);
  if (same !== 1) throw disagree();
  return lastCounts(rust);
}

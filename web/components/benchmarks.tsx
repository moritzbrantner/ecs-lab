"use client";

import { ChartBars } from "@moritzbrantner/charts/plain";
import { Table, type TableColumnDef } from "@moritzbrantner/tables/table";
import { Button } from "@moritzbrantner/ui/components/stable/button";
import { Label } from "@moritzbrantner/ui/components/stable/label";
import {
  NativeSelect,
  NativeSelectOption,
} from "@moritzbrantner/ui/components/stable/native-select";
import {
  PageContent,
  PageDescription,
  PageHeader,
  PageTitle,
  Surface,
  SurfaceContent,
  SurfaceHeader,
  SurfaceTitle,
} from "@moritzbrantner/ui/shell";
import { Suspense, useMemo, useState } from "react";

import { formatCount, messageOf } from "../lib/format";
import { useQuery } from "../lib/query";
import { sourceOf } from "../lib/repository";
import { loadRust } from "../lib/rust";
import {
  type Committed,
  type Counts,
  type Own,
  charts,
  conclusionOf,
  countOwn,
  countWorkload,
  counters,
  storages,
  workloads,
} from "../lib/benchmarks";
import { useRust } from "../lib/use-rust";
import { Loading } from "./loading";
import { NumberField } from "./number-field";

type Props = { committed: Committed };

export function Benchmarks({ committed }: Props) {
  return (
    <PageContent>
      <PageHeader>
        <div>
          <PageTitle>The same work, stored in four ways</PageTitle>
          <PageDescription>
            All four storages end with the same world. These counts show what each had to do for it.
            They are the same on every computer.
          </PageDescription>
        </div>
      </PageHeader>
      <Suspense fallback={<Comparison committed={committed} workload={usual} show={() => {}} />}>
        <LinkedComparison committed={committed} />
      </Suspense>
      <Storages />
      <AllCounts committed={committed} />
    </PageContent>
  );
}

const own = "own";
/** The storages differ in every chart. */
const usual = "quarter-1024";

/** `?workload=churn-128` chooses the workload. */
function LinkedComparison({ committed }: Props) {
  const [query, setQuery] = useQuery();
  const asked = query.get("workload");
  const workload = asked === own || (asked && asked in committed) ? asked : usual;
  return (
    <Comparison
      committed={committed}
      workload={workload}
      show={(id) => setQuery({ workload: id === usual ? undefined : id }, "push")}
    />
  );
}

function Comparison(props: Props & { workload: string; show(workload: string): void }) {
  const { committed, workload, show } = props;
  return (
    <Surface aria-label="Comparison" className="grid gap-5">
      <SurfaceHeader className="grid gap-1.5 sm:max-w-md">
        <Label htmlFor="workload">Workload</Label>
        <NativeSelect id="workload" value={workload} onChange={(event) => show(event.target.value)}>
          {workloads.map(({ id, label }) => (
            <NativeSelectOption key={id} value={id}>
              {label}
            </NativeSelectOption>
          ))}
          <NativeSelectOption value={own}>Your own</NativeSelectOption>
        </NativeSelect>
      </SurfaceHeader>
      <SurfaceContent className="grid gap-6">
        {workload === own ? (
          <OwnWorkload />
        ) : (
          <>
            <Charts counts={committed[workload]!} />
            <Recount committed={committed} />
          </>
        )}
      </SurfaceContent>
    </Surface>
  );
}

function Charts({ counts }: { counts: Counts[] }) {
  return (
    <div className="grid gap-x-8 gap-y-6 lg:grid-cols-2">
      <p className="max-w-prose lg:col-span-2">{conclusionOf(counts)}</p>
      {charts.map(({ counter, label }) => {
        const none = counts.every((storage) => storage[counter] === 0);
        return (
          <section key={counter} aria-label={label} className="grid content-start gap-2">
            <h2 className="font-semibold">{label}</h2>
            {none ? (
              <p className="text-sm text-muted-foreground">None in any storage</p>
            ) : (
              <ChartBars
                ariaLabel={label}
                bars={storages.map((storage, index) => ({
                  id: storage.id,
                  label: storage.label,
                  value: counts[index]![counter],
                }))}
                formatValue={formatCount}
              />
            )}
          </section>
        );
      })}
    </div>
  );
}

function OwnWorkload() {
  const { rust, problem, retry } = useRust();
  const [chosen, setChosen] = useState<Own>({
    churn: false,
    entities: 500,
    rounds: 8,
    every: 2,
  });
  const counts = useMemo(() => rust && countOwn(rust, chosen), [rust, chosen]);
  return (
    <>
      <div className="grid gap-5 sm:grid-cols-2 lg:grid-cols-4">
        <div className="grid content-start gap-1.5">
          <Label htmlFor="kind">Kind</Label>
          <NativeSelect
            id="kind"
            value={chosen.churn ? "churn" : "motion"}
            onChange={(event) => setChosen({ ...chosen, churn: event.target.value === "churn" })}
          >
            <NativeSelectOption value="motion">Entities move</NativeSelectOption>
            <NativeSelectOption value="churn">Components come and go</NativeSelectOption>
          </NativeSelect>
        </div>
        <NumberField
          name="Entities"
          value={chosen.entities}
          min={0}
          max={2000}
          step={50}
          change={(entities) => setChosen({ ...chosen, entities })}
        />
        <NumberField
          name="Rounds"
          value={chosen.rounds}
          min={0}
          max={16}
          change={(rounds) => setChosen({ ...chosen, rounds })}
        />
        {chosen.churn ? (
          <p className="text-sm text-muted-foreground">Every entity moves in this kind.</p>
        ) : (
          <NumberField
            name="Entities per moving one"
            value={chosen.every}
            min={1}
            max={64}
            change={(every) => setChosen({ ...chosen, every })}
          />
        )}
      </div>
      {counts ? <Charts counts={counts} /> : <Loading problem={problem} retry={retry} />}
    </>
  );
}

/** Runs the same Rust code on this device and compares every number with the committed one. */
function Recount({ committed }: Props) {
  const [status, setStatus] = useState<string>();

  async function recount() {
    setStatus("Counting");
    try {
      const rust = await loadRust();
      const different = workloads.filter(
        ({ id }, index) =>
          JSON.stringify(countWorkload(rust, index)) !== JSON.stringify(committed[id]),
      );
      setStatus(
        different.length === 0
          ? `All ${workloads.length * storages.length * counters.length} counts are the same on this device`
          : `Different on this device: ${different.map(({ label }) => label).join("; ")}`,
      );
    } catch (cause) {
      setStatus(`The count stopped. ${messageOf(cause)}`);
    }
  }

  return (
    <div className="flex flex-wrap items-center gap-3">
      <Button variant="outline" onClick={recount}>
        Count again on this device
      </Button>
      <p role="status" className="text-sm text-muted-foreground">
        {status}
      </p>
    </div>
  );
}

function Storages() {
  return (
    <Surface aria-label="The four storages">
      <SurfaceContent>
        <dl className="grid gap-4 text-sm sm:grid-cols-2">
          {storages.map(({ id, label, description, source }) => (
            <div key={id} className="grid content-start gap-1">
              <dt className="font-medium">
                <a className="underline" href={sourceOf(source)}>
                  {label}
                </a>
              </dt>
              <dd className="text-muted-foreground">{description}</dd>
            </div>
          ))}
        </dl>
      </SurfaceContent>
    </Surface>
  );
}

type Row = { workload: string; storage: string; counts: Counts };

const columns: TableColumnDef<Row>[] = [
  { id: "workload", header: "Workload", accessor: "workload", cellClassName: "min-w-36" },
  { id: "storage", header: "Storage", accessor: "storage", cellClassName: "whitespace-nowrap" },
  ...counters.map((name): TableColumnDef<Row> => ({
    id: name,
    header: name.replaceAll("_", " "),
    align: "end",
    accessor: ({ counts }) => formatCount(counts[name]),
  })),
];

function AllCounts({ committed }: Props) {
  return (
    <Surface aria-label="All counts" className="grid gap-4">
      <SurfaceHeader>
        <SurfaceTitle>All counts</SurfaceTitle>
      </SurfaceHeader>
      <SurfaceContent className="grid gap-4">
        <p className="text-sm text-muted-foreground">
          Scroll inside the table for all {workloads.length} workloads and {counters.length} counts.
        </p>
        <Table
          ariaLabel="All counts"
          className="[&>div]:max-h-96"
          columns={columns}
          density="compact"
          rowKey={({ workload, storage }) => `${workload} ${storage}`}
          rows={workloads.flatMap(({ id, label }) =>
            storages.map((storage, index) => ({
              workload: label,
              storage: storage.label,
              counts: committed[id]![index]!,
            })),
          )}
        />
        <p className="flex flex-wrap gap-4 text-sm">
          <a className="underline" href={sourceOf("crates/storage-matrix/src/lib.rs")}>
            Workloads and counting code
          </a>
          <a className="underline" href={sourceOf(".performance/storage-ratchet.tsv")}>
            Committed counts
          </a>
          <a className="underline" href={sourceOf("docs/experiments/storage-ratchets.md")}>
            Which changes are allowed
          </a>
          <a className="underline" href={sourceOf("docs/physics-performance.md")}>
            Physics measurements
          </a>
        </p>
      </SurfaceContent>
    </Surface>
  );
}

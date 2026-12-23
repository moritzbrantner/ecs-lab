"use client";

import { Button } from "@moritzbrantner/ui/components/stable/button";
import { Label } from "@moritzbrantner/ui/components/stable/label";
import {
  NativeSelect,
  NativeSelectOption,
} from "@moritzbrantner/ui/components/stable/native-select";
import {
  Table,
  TableBody,
  TableCell,
  TableHead,
  TableHeader,
  TableRow,
} from "@moritzbrantner/ui/components/stable/table";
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
  countOwn,
  countWorkload,
  counters,
  storages,
  workloads,
} from "../lib/storage";
import { useRust } from "../lib/use-rust";
import { ValueSlider } from "./value-slider";

type Props = { committed: Committed };

export function Storage({ committed }: Props) {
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
      {charts.map(({ counter, label }) => {
        const largest = Math.max(...counts.map((storage) => storage[counter]));
        return (
          <section key={counter} aria-label={label} className="grid content-start gap-2">
            <h2 className="font-medium">{label}</h2>
            {largest === 0 ? (
              <p className="text-sm text-muted-foreground">None in any storage</p>
            ) : (
              <ul className="grid gap-1.5 text-sm">
                {storages.map((storage, index) => (
                  <Bar
                    key={storage.id}
                    label={storage.label}
                    value={counts[index]![counter]}
                    largest={largest}
                  />
                ))}
              </ul>
            )}
          </section>
        );
      })}
    </div>
  );
}

function Bar({ label, value, largest }: { label: string; value: number; largest: number }) {
  return (
    <li className="grid gap-x-4 gap-y-0.5 sm:grid-cols-[13rem_1fr] sm:items-center">
      <span>{label}</span>
      <span className="flex items-center gap-2">
        <span
          aria-hidden="true"
          className="h-3.5 rounded-r-sm bg-(--series-1)"
          style={{ width: `max(${value && 2}px, calc((100% - 5rem) * ${value / largest}))` }}
        />
        <span className="tabular-nums">{formatCount(value)}</span>
      </span>
    </li>
  );
}

function OwnWorkload() {
  const { rust, problem } = useRust();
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
        <ValueSlider
          label="Entities"
          value={chosen.entities}
          shown={formatCount(chosen.entities)}
          min={0}
          max={2000}
          step={50}
          change={(entities) => setChosen({ ...chosen, entities })}
        />
        <ValueSlider
          label="Rounds"
          value={chosen.rounds}
          min={0}
          max={16}
          change={(rounds) => setChosen({ ...chosen, rounds })}
        />
        <ValueSlider
          label="Entities per moving one"
          value={chosen.every}
          shown={chosen.churn ? "all move" : String(chosen.every)}
          min={1}
          max={64}
          disabled={chosen.churn}
          change={(every) => setChosen({ ...chosen, every })}
        />
      </div>
      {counts ? <Charts counts={counts} /> : <p role="status">{problem ?? "Loading"}</p>}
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

function AllCounts({ committed }: Props) {
  return (
    <Surface aria-label="All counts" className="grid gap-4">
      <SurfaceHeader>
        <SurfaceTitle>All counts</SurfaceTitle>
      </SurfaceHeader>
      <SurfaceContent className="grid gap-4">
        <div className="max-h-96 overflow-auto">
          <Table>
            <TableHeader>
              <TableRow>
                <TableHead>Workload</TableHead>
                <TableHead>Storage</TableHead>
                {counters.map((name) => (
                  <TableHead key={name} className="text-right">
                    {name.replaceAll("_", " ")}
                  </TableHead>
                ))}
              </TableRow>
            </TableHeader>
            <TableBody>
              {workloads.flatMap(({ id }) =>
                storages.map((storage, index) => (
                  <TableRow key={`${id} ${storage.id}`} className="tabular-nums">
                    <TableCell>{id}</TableCell>
                    <TableCell>{storage.id}</TableCell>
                    {counters.map((name) => (
                      <TableCell key={name} className="text-right">
                        {formatCount(committed[id]![index]![name])}
                      </TableCell>
                    ))}
                  </TableRow>
                )),
              )}
            </TableBody>
          </Table>
        </div>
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

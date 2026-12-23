"use client";

import { Button } from "@moritzbrantner/ui/components/stable/button";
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

import { useQuery } from "../lib/query";
import { useRust } from "../lib/use-rust";
import {
  type World as WorldState,
  type WorldFrame,
  addEntity,
  fields,
  maxEntities,
  maxSteps,
  removeEntity,
  runWorld,
  setField,
  showField,
  startWorld,
} from "../lib/world";
import { PairCheck } from "./pair-check";
import { ValueSlider } from "./value-slider";

/** `?webgpu=1` checks the overlaps on the GPU. */
export function World() {
  const { rust, problem } = useRust();
  const [world, setWorld] = useState(startWorld);
  const frame = useMemo(() => rust && runWorld(rust, world), [rust, world]);
  const selected = world.entities.find(({ id }) => id === world.selected)!;
  const select = (id: number) => setWorld((current) => ({ ...current, selected: id }));

  return (
    <PageContent>
      <PageHeader>
        <div>
          <PageTitle>Change components, and Rust moves the entities</PageTitle>
          <PageDescription>
            Each entity is only a number. Position, velocity, size and material are stored beside
            it, and the physics step reads them.
          </PageDescription>
        </div>
      </PageHeader>
      <div className="grid gap-4 lg:grid-cols-[minmax(0,1fr)_21rem] lg:items-start">
        <div className="grid gap-3">
          <WorldPicture frame={frame} selected={selected.id} select={select} />
          <div className="grid gap-4 sm:grid-cols-[1fr_auto] sm:items-end">
            <ValueSlider
              label="Physics steps"
              value={world.steps}
              min={0}
              max={maxSteps}
              change={(steps) => setWorld({ ...world, steps })}
            />
            <div className="flex flex-wrap gap-2">
              <Button
                disabled={world.steps >= maxSteps}
                onClick={() => setWorld({ ...world, steps: world.steps + 1 })}
              >
                One step
              </Button>
              <Button variant="outline" onClick={() => setWorld(startWorld)}>
                Reset
              </Button>
            </div>
          </div>
          <p role="status" className="text-sm">
            {problem ?? (frame ? describe(frame.touching) : "Loading the physics")}
          </p>
          <Suspense>{frame ? <LinkedPairCheck frame={frame} /> : null}</Suspense>
        </div>
        <Surface aria-label="Components" className="grid gap-4">
          <SurfaceHeader>
            <SurfaceTitle>Entity {selected.id}</SurfaceTitle>
          </SurfaceHeader>
          <SurfaceContent className="grid gap-4">
            {fields.map(({ id, label, ...range }) => (
              <ValueSlider
                key={id}
                label={label}
                value={selected[id]}
                shown={showField(id, selected[id])}
                {...range}
                change={(value) => setWorld(setField(world, id, value))}
              />
            ))}
          </SurfaceContent>
        </Surface>
      </div>
      <Entities world={world} frame={frame} select={select} change={setWorld} />
    </PageContent>
  );
}

function describe(touching: [number, number][]) {
  if (touching.length === 0) return "No entities overlap after these steps";
  const pairs = touching.map(([left, right]) => `${left} and ${right}`);
  return `Overlapping after these steps: ${pairs.join(", ")}`;
}

function LinkedPairCheck({ frame }: { frame: WorldFrame }) {
  const [query, setQuery] = useQuery();
  return (
    <PairCheck
      on={query.get("webgpu") === "1"}
      change={(on) => setQuery({ webgpu: on ? "1" : undefined }, "replace")}
      bounds={frame.bounds}
      words={frame.words}
      moving={false}
    />
  );
}

/** Dashed outlines show where the entities start. Upwards is positive in Rust and negative in SVG. */
function WorldPicture(props: {
  frame: WorldFrame | undefined;
  selected: number;
  select(id: number): void;
}) {
  const { frame, selected, select } = props;
  const touching = new Set(frame?.touching.flat());
  return (
    <svg
      viewBox="-48 -28 96 56"
      role="img"
      aria-label="The world after these steps"
      className="w-full rounded-lg border bg-card select-none"
    >
      <marker id="arrow" viewBox="0 0 4 4" refX={2} refY={2} markerWidth={4} orient="auto">
        <path d="M0 0 4 2 0 4z" className="fill-foreground" />
      </marker>
      {frame?.entities.map(({ id, x, y, half }) => (
        <rect
          key={id}
          x={x - half}
          y={-y - half}
          width={half * 2}
          height={half * 2}
          className="fill-none stroke-muted-foreground/50 stroke-[0.2] [stroke-dasharray:1_1]"
        />
      ))}
      {frame?.entities.map(({ id, nowX, nowY, half, vx, vy }) => (
        <g
          key={id}
          data-entity={id}
          data-touching={touching.has(id)}
          className="cursor-pointer"
          onClick={() => select(id)}
        >
          <rect
            x={nowX - half}
            y={-nowY - half}
            width={half * 2}
            height={half * 2}
            rx={0.4}
            className={touching.has(id) ? "fill-destructive/30" : "fill-(--charts-series-1)/30"}
            stroke={touching.has(id) ? "var(--destructive)" : "var(--charts-series-1)"}
            strokeWidth={id === selected ? 0.8 : 0.25}
          />
          <text
            x={nowX}
            y={-nowY - half - 1}
            fontSize={3}
            textAnchor="middle"
            className="fill-foreground"
          >
            {id}
          </text>
          <line
            x1={nowX}
            y1={-nowY}
            x2={nowX + vx * 2}
            y2={-nowY - vy * 2}
            markerEnd="url(#arrow)"
            className="stroke-foreground stroke-[0.4]"
          />
        </g>
      ))}
    </svg>
  );
}

function Entities(props: {
  world: WorldState;
  frame: WorldFrame | undefined;
  select(id: number): void;
  change(world: WorldState): void;
}) {
  const { world, frame, select, change } = props;
  return (
    <Surface aria-label="Entities" className="grid gap-4">
      <SurfaceHeader className="flex flex-wrap items-center justify-between gap-2">
        <SurfaceTitle>All entities</SurfaceTitle>
        <div className="flex gap-2">
          <Button
            disabled={world.entities.length >= maxEntities}
            onClick={() => change(addEntity(world))}
          >
            Add entity
          </Button>
          <Button
            variant="outline"
            disabled={world.entities.length <= 1}
            onClick={() => change(removeEntity(world))}
          >
            Remove entity {world.selected}
          </Button>
        </div>
      </SurfaceHeader>
      <SurfaceContent className="overflow-x-auto">
        <Table>
          <TableHeader>
            <TableRow>
              <TableHead>Entity</TableHead>
              {fields.map(({ id, label }) => (
                <TableHead key={id} className="text-right">
                  {label}
                </TableHead>
              ))}
              <TableHead className="text-right">After the steps</TableHead>
            </TableRow>
          </TableHeader>
          <TableBody>
            {world.entities.map((entity, index) => {
              const now = frame?.entities[index];
              return (
                <TableRow key={entity.id} className="tabular-nums">
                  <TableCell>
                    <Button
                      size="sm"
                      variant={entity.id === world.selected ? "default" : "outline"}
                      aria-pressed={entity.id === world.selected}
                      onClick={() => select(entity.id)}
                    >
                      Entity {entity.id}
                    </Button>
                  </TableCell>
                  {fields.map(({ id }) => (
                    <TableCell key={id} className="text-right">
                      {showField(id, entity[id])}
                    </TableCell>
                  ))}
                  <TableCell className="text-right">
                    {now ? `${now.nowX}, ${now.nowY}` : null}
                  </TableCell>
                </TableRow>
              );
            })}
          </TableBody>
        </Table>
      </SurfaceContent>
    </Surface>
  );
}

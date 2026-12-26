"use client";

import { Button } from "@moritzbrantner/ui/components/stable/button";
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
import { Suspense, useEffect, useMemo, useState } from "react";

import { useQuery } from "../lib/query";
import { useRust } from "../lib/use-rust";
import {
  type Field,
  type World as WorldState,
  type WorldFrame,
  components,
  fields,
  maxSteps,
  runWorld,
  scaleOf,
  setField,
  startWorld,
} from "../lib/world";
import { EntityTable } from "./entity-table";
import { Loading } from "./loading";
import { NumberField } from "./number-field";
import { PairCheck } from "./pair-check";
import { ValueSlider } from "./value-slider";
import { WorldPicture, stepMilliseconds } from "./world-picture";

type Undo = { by: "remove" | "reset"; text: string; world: WorldState };

/** `?webgpu=1` checks the overlaps on the GPU. */
export function World() {
  const { rust, problem, retry } = useRust();
  const [world, setWorld] = useState(startWorld);
  const [undo, setUndo] = useState<Undo>();
  const [playing, setPlaying] = useState(false);
  const [editing, setEditing] = useState<Field>();
  const frame = useMemo(() => rust && runWorld(rust, world), [rust, world]);
  const last = useMemo(
    () => rust && runWorld(rust, { entities: world.entities, selected: 0, steps: maxSteps }),
    [rust, world.entities],
  );
  const selected = world.entities.find(({ id }) => id === world.selected)!;
  const select = (id: number) => setWorld((current) => ({ ...current, selected: id }));

  function change(next: WorldState, back?: Undo) {
    setWorld(next);
    setUndo(back);
  }

  function goTo(steps: number) {
    setPlaying(false);
    setWorld({ ...world, steps });
  }

  function run() {
    if (matchMedia("(prefers-reduced-motion: reduce)").matches) return goTo(maxSteps);
    if (world.steps >= maxSteps) setWorld({ ...world, steps: 0 });
    setPlaying(true);
  }

  useEffect(() => {
    if (!playing) return;
    const timer = setTimeout(() => {
      if (world.steps >= maxSteps) setPlaying(false);
      else setWorld((current) => ({ ...current, steps: current.steps + 1 }));
    }, stepMilliseconds);
    return () => clearTimeout(timer);
  }, [playing, world.steps]);

  const notice = (by: Undo["by"]) =>
    undo?.by === by ? (
      <div className="flex flex-wrap items-center gap-3 text-sm">
        <p role="status">{undo.text}</p>
        <Button variant="outline" onClick={() => change(undo.world)}>
          Undo
        </Button>
      </div>
    ) : null;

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
      <div className="grid gap-4 max-lg:[&_:is(button,input,[role=slider])]:scroll-mt-64 lg:grid-cols-[minmax(0,1fr)_21rem] lg:items-start">
        {/* On a phone the parts are items of the outer grid, so the picture stays in view above them. */}
        <div className="contents min-w-0 gap-4 lg:grid">
          <div className="z-20 min-w-0 bg-background max-lg:[@media(min-height:600px)]:sticky max-lg:[@media(min-height:600px)]:top-0">
            <WorldPicture
              entities={world.entities}
              frame={frame}
              last={last}
              selected={selected.id}
              playing={playing}
              select={select}
            />
          </div>
          <div className="grid min-w-0 gap-3">
            <p className="max-w-prose text-sm text-muted-foreground">
              Dashed: where each entity starts, with an arrow for its velocity. Solid: where it is
              now, red if it overlaps another one. In every step an entity moves by its velocity,
              and entities that meet push each other.
            </p>
            <div className="grid gap-4 sm:grid-cols-[1fr_auto] sm:items-end">
              <ValueSlider
                label="Physics steps"
                value={world.steps}
                shown={`${world.steps} of ${maxSteps}`}
                min={0}
                max={maxSteps}
                change={goTo}
              />
              <div className="flex flex-wrap gap-2">
                <Button disabled={!frame} onClick={() => (playing ? setPlaying(false) : run())}>
                  {playing ? "Pause" : "Run"}
                </Button>
                <Button
                  variant="outline"
                  disabled={!frame || world.steps >= maxSteps}
                  onClick={() => goTo(world.steps + 1)}
                >
                  One step
                </Button>
                <Button
                  variant="outline"
                  onClick={() => {
                    setPlaying(false);
                    const same = world.entities === startWorld.entities;
                    change(
                      startWorld,
                      same ? undefined : { by: "reset", text: "The first world is back.", world },
                    );
                  }}
                >
                  Reset
                </Button>
              </div>
            </div>
            {frame ? (
              <p role="status" className="text-sm">
                {describe(frame.touching)}
              </p>
            ) : (
              <Loading problem={problem} retry={retry} />
            )}
            {notice("reset")}
            <Suspense>{frame ? <LinkedPairCheck frame={frame} moving={playing} /> : null}</Suspense>
          </div>
          <EntityTable
            world={world}
            frame={frame}
            editing={editing}
            select={select}
            change={change}
            remove={(next) =>
              change(next, { by: "remove", text: `Entity ${selected.id} is removed.`, world })
            }
            notice={notice("remove")}
          />
        </div>
        <Surface aria-label="Components" className="grid gap-4 lg:sticky lg:top-4">
          <SurfaceHeader>
            <SurfaceTitle>Entity {selected.id}</SurfaceTitle>
          </SurfaceHeader>
          <SurfaceContent className="grid gap-4" onBlur={() => setEditing(undefined)}>
            {components.map(({ label, note, values }) => (
              <fieldset key={label} className="grid min-w-0 grid-cols-2 gap-x-4 gap-y-2">
                <legend className="mb-2 text-sm font-medium">
                  {label} <span className="font-normal text-muted-foreground">{note}</span>
                </legend>
                {values.map(([id, short]) => {
                  const { label: name, ...range } = fields.find((field) => field.id === id)!;
                  return (
                    <NumberField
                      // A half typed number belongs to the entity it was typed for.
                      key={`${selected.id} ${id}`}
                      {...range}
                      name={name}
                      label={short}
                      value={selected[id]}
                      scale={scaleOf(id)}
                      change={(value) => change(setField(world, id, value))}
                      focus={() => setEditing(id)}
                    />
                  );
                })}
              </fieldset>
            ))}
          </SurfaceContent>
        </Surface>
      </div>
    </PageContent>
  );
}

function describe(touching: [number, number][]) {
  if (touching.length === 0) return "No entities overlap after these steps";
  const pairs = touching.map(([left, right]) => `${left} and ${right}`);
  return `Overlapping after these steps: ${pairs.join(", ")}`;
}

function LinkedPairCheck({ frame, moving }: { frame: WorldFrame; moving: boolean }) {
  const [query, setQuery] = useQuery();
  return (
    <PairCheck
      on={query.get("webgpu") === "1"}
      change={(on) => setQuery({ webgpu: on ? "1" : undefined }, "replace")}
      bounds={frame.bounds}
      words={frame.words}
      moving={moving}
    />
  );
}

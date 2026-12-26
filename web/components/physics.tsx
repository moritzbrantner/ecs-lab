"use client";

import { Button } from "@moritzbrantner/ui/components/stable/button";
import { Label } from "@moritzbrantner/ui/components/stable/label";
import {
  NativeSelect,
  NativeSelectOption,
} from "@moritzbrantner/ui/components/stable/native-select";
import { PageContent, PageDescription, PageHeader, PageTitle } from "@moritzbrantner/ui/shell";
import { type ReactNode, Suspense, useEffect, useMemo, useState } from "react";

import { type PhysicsScene, formerAnchors, physicsSceneOf, physicsScenes } from "../lib/physics";
import { useQuery } from "../lib/query";
import { sourceOf } from "../lib/repository";
import type { Rust } from "../lib/rust";
import { type RoomFrame, room } from "../lib/scenes/room";
import type { Scene } from "../lib/scenes/scene";
import { stepsPerSecond, usePlayback } from "../lib/use-playback";
import { useRust } from "../lib/use-rust";
import { Loading } from "./loading";
import { Materials } from "./materials";
import { PairCheck } from "./pair-check";
import { Stage } from "./stage";
import { ValueSlider } from "./value-slider";

export function Physics() {
  return (
    <Suspense fallback={<Page scene={physicsScenes[0]} show={() => {}} />}>
      <LinkedPhysics />
    </Suspense>
  );
}

/** `?scene=tower&step=120` opens a scene at a step, and `webgpu=1` checks the pairs. */
function LinkedPhysics() {
  const [query, setQuery] = useQuery();
  const { rust, problem, retry } = useRust();
  const scene = physicsSceneOf(query.get("scene"));
  const webgpu = query.get("webgpu") === "1" ? "1" : undefined;
  const sceneQuery = (id: PhysicsScene["id"]) => (id === physicsScenes[0].id ? undefined : id);

  useEffect(() => {
    const former = formerAnchors[window.location.hash];
    if (former) setQuery({ scene: former }, "replace");
  }, [setQuery]);

  return (
    <Page scene={scene} show={(id) => setQuery({ scene: sceneQuery(id), webgpu }, "push")}>
      {rust ? (
        <Experiment
          key={scene.id}
          rust={rust}
          scene={scene}
          address={{
            step: Number.parseInt(query.get("step") ?? "") || 0,
            webgpu: webgpu !== undefined,
          }}
          change={({ step, webgpu: check }) =>
            setQuery(
              {
                scene: sceneQuery(scene.id),
                step: step ? String(step) : undefined,
                webgpu: check ? "1" : undefined,
              },
              "replace",
            )
          }
        />
      ) : (
        <Loading problem={problem} retry={retry} />
      )}
    </Page>
  );
}

function Page(props: {
  scene: PhysicsScene;
  show(id: PhysicsScene["id"]): void;
  children?: ReactNode;
}) {
  const { scene, show, children } = props;
  return (
    <PageContent>
      <PageHeader>
        <div className="grid gap-3">
          <div role="group" aria-label="Scene" className="flex flex-wrap gap-2">
            {physicsScenes.map(({ id, label }) => (
              <Button
                key={id}
                variant={id === scene.id ? "default" : "outline"}
                aria-pressed={id === scene.id}
                onClick={() => show(id)}
              >
                {label}
              </Button>
            ))}
          </div>
          <PageTitle>{scene.title}</PageTitle>
          <PageDescription>{scene.description}</PageDescription>
        </div>
      </PageHeader>
      {children}
      <p className="max-w-prose text-sm text-muted-foreground">
        Rapier, a Rust physics engine, computes 60 steps for every second. The lab stores each
        result as whole numbers in the components of the entities. The page only draws them.{" "}
        <a className="underline" href={sourceOf("docs/experiments/physics.md")}>
          How the physics is tested
        </a>
      </p>
    </PageContent>
  );
}

type Address = { step: number; webgpu: boolean };

function Experiment(props: {
  rust: Rust;
  scene: PhysicsScene;
  address: Address;
  change(address: Address): void;
}) {
  const { rust, scene, address, change } = props;
  const steps = useMemo(() => scene.steps(rust), [rust, scene]);
  const playback = usePlayback(steps, Math.max(0, Math.min(steps, address.step)), (step) =>
    change({ ...address, step }),
  );
  const controls = <Playback steps={steps} playback={playback} />;
  if (scene.id === "materials") {
    return (
      <div className="grid gap-4">
        {controls}
        <Materials rust={rust} step={playback.step} />
      </div>
    );
  }
  return (
    <InSpace
      rust={rust}
      // Every scene reads its own kind of frame and is the only one that uses it.
      scene={scene.scene as Scene<unknown>}
      label={scene.title}
      step={playback.step}
      controls={controls}
      more={(frame) =>
        scene.scene === room ? (
          <RoomDetails
            frame={frame as RoomFrame}
            moving={playback.playing}
            check={address.webgpu}
            setCheck={(webgpu) => change({ step: playback.step, webgpu })}
          />
        ) : null
      }
    />
  );
}

function InSpace<Frame>(props: {
  rust: Rust;
  scene: Scene<Frame>;
  label: string;
  step: number;
  controls: ReactNode;
  more(frame: Frame): ReactNode;
}) {
  const { rust, scene, label, step, controls, more } = props;
  const frame = useMemo(() => scene.read(rust, step), [rust, scene, step]);
  return (
    <div className="grid gap-4 lg:grid-cols-[minmax(0,1fr)_19rem] lg:items-start">
      <Stage scene={scene} frame={frame} label={label} />
      <div className="grid gap-5">
        {controls}
        <dl
          aria-label="This step"
          className="grid grid-cols-[1fr_auto] gap-x-4 gap-y-1 text-sm tabular-nums"
        >
          {scene.facts(frame).map(([name, value]) => (
            <div key={name} className="contents">
              <dt className="text-muted-foreground">{name}</dt>
              <dd className="text-right">{value}</dd>
            </div>
          ))}
        </dl>
        {more(frame)}
      </div>
    </div>
  );
}

function RoomDetails(props: {
  frame: RoomFrame;
  moving: boolean;
  check: boolean;
  setCheck(on: boolean): void;
}) {
  const { frame, moving, check, setCheck } = props;
  const bounds = useMemo(() => frame.bodies.map((body) => body.bounds), [frame]);
  return (
    <>
      <PairCheck on={check} change={setCheck} bounds={bounds} words={frame.words} moving={moving} />
      <details className="text-sm">
        <summary className="cursor-pointer py-2.5">Overlapping pairs</summary>
        <ul aria-label="Overlapping pairs" className="mt-2 max-h-48 overflow-y-auto">
          {frame.touching.map((pair) => (
            <li key={pair}>{pair}</li>
          ))}
        </ul>
      </details>
    </>
  );
}

const strides = [1, 2, 4, 8, 15, 30, 60];

function Playback(props: { steps: number; playback: ReturnType<typeof usePlayback> }) {
  const { steps, playback } = props;
  const { step, playing, preview, stopAt, play } = playback;
  const [stride, setStride] = useState(1);
  return (
    <section aria-label="Playback" className="grid gap-4">
      <ValueSlider
        label="Step"
        value={step}
        shown={`${step} of ${steps}, ${(step / stepsPerSecond).toFixed(2)} s`}
        min={0}
        max={steps}
        change={preview}
        commit={stopAt}
      />
      <div className="flex flex-wrap gap-2">
        <Button onClick={() => (playing ? stopAt(step) : play())}>
          {playing ? "Pause" : "Run"}
        </Button>
        <Button variant="outline" disabled={step === 0} onClick={() => stopAt(step - stride)}>
          Back
        </Button>
        <Button variant="outline" disabled={step >= steps} onClick={() => stopAt(step + stride)}>
          Forward
        </Button>
        <Button variant="outline" onClick={() => stopAt(0)}>
          Reset
        </Button>
      </div>
      <div className="flex items-center gap-2">
        <Label htmlFor="stride">Back and forward by</Label>
        <NativeSelect
          id="stride"
          value={stride}
          onChange={(event) => setStride(Number(event.target.value))}
        >
          {strides.map((value) => (
            <NativeSelectOption key={value} value={value}>
              {value === 1 ? "1 step" : `${value} steps`}
            </NativeSelectOption>
          ))}
        </NativeSelect>
      </div>
    </section>
  );
}

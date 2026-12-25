"use client";

import { useMemo } from "react";

import type { Rust } from "../lib/rust";
import { type Trace, readTraces, restHeight } from "../lib/scenes/materials";

/** The path of every body, with a dot where it is now. */
export function Materials({ rust, step }: { rust: Rust; step: number }) {
  const traces = useMemo(() => readTraces(rust), [rust]);
  const points = traces.flatMap((trace) => trace.points);
  const width = Math.max(...points.map(({ x }) => x));
  const height = Math.max(...points.map(({ y }) => y));
  return (
    <ul className="grid grid-cols-2 gap-2 sm:gap-4 lg:grid-cols-3">
      {traces.map((trace) => (
        <li key={trace.name}>
          <Path trace={trace} step={step} width={width} height={height} />
        </li>
      ))}
    </ul>
  );
}

function Path(props: { trace: Trace; step: number; width: number; height: number }) {
  const { trace, step, width, height } = props;
  const { name, restitution, friction, points, rebound } = trace;
  const place = ({ x, y }: { x: number; y: number }) =>
    [6 + (x / width) * 148, 60 - ((y - restHeight) / (height - restHeight)) * 52] as const;
  const [x, y] = place(points[step]!);
  return (
    <figure className="grid h-full content-start gap-2 rounded-lg border bg-card p-3">
      <svg viewBox="0 0 160 66" role="img" aria-label={`Path of ${name}`} className="w-full">
        <line x1={2} x2={158} y1={64} y2={64} className="stroke-muted-foreground/60" />
        <polyline
          points={points.map((point) => place(point).join()).join(" ")}
          fill="none"
          stroke="var(--charts-series-1)"
          strokeWidth={1.2}
        />
        <circle cx={x} cy={y} r={4} fill="var(--charts-series-1)" />
      </svg>
      <figcaption className="text-sm">
        <span className="block font-medium">{name}</span>
        <span className="text-muted-foreground">
          Bounce {restitution.toFixed(2)}, friction {friction.toFixed(2)}. Jumps back to{" "}
          {(rebound - restHeight).toFixed(2)} and slides {points.at(-1)!.x.toFixed(2)}.
        </span>
      </figcaption>
    </figure>
  );
}

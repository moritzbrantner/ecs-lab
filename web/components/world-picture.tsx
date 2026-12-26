"use client";

import type { Entity, WorldFrame } from "../lib/world";

const [halfWidth, halfHeight] = [48, 28];
/** Room for the name above an entity. */
const margin = 5;

/** How much more than the usual world has to be shown, so that no entity leaves the picture. */
function zoomOut(entities: Entity[], frames: (WorldFrame | undefined)[]) {
  const places = [
    ...entities.map(({ x, y, half }) => ({ x, y, half })),
    ...frames.flatMap(
      (frame) => frame?.entities.map(({ nowX, nowY, half }) => ({ x: nowX, y: nowY, half })) ?? [],
    ),
  ];
  return Math.max(
    1,
    ...places.map(({ x, half }) => (Math.abs(x) + half + 1) / halfWidth),
    ...places.map(({ y, half }) => (Math.abs(y) + half + margin) / halfHeight),
  );
}

/**
 * Dashed outlines show where the entities start. They need no Rust, so they are there while it
 * loads. Upwards is positive in Rust and negative in SVG.
 */
export function WorldPicture(props: {
  entities: Entity[];
  frame: WorldFrame | undefined;
  /** The world after the last step, so that the picture keeps its scale between the steps. */
  last: WorldFrame | undefined;
  selected: number;
  playing: boolean;
  select(id: number): void;
}) {
  const { entities, frame, last, selected, playing, select } = props;
  const touching = new Set(frame?.touching.flat());
  const out = zoomOut(entities, [frame, last]);
  return (
    <svg
      viewBox={[-halfWidth, -halfHeight, 2 * halfWidth, 2 * halfHeight]
        .map((value) => value * out)
        .join(" ")}
      role="img"
      aria-label="The world after these steps"
      className="block w-full rounded-lg border bg-card select-none"
    >
      <marker id="arrow" viewBox="0 0 4 4" refX={2} refY={2} markerWidth={4} orient="auto">
        <path d="M0 0 4 2 0 4z" className="fill-muted-foreground" />
      </marker>
      {entities.map(({ id, x, y, half, vx, vy }) => (
        <g
          key={id}
          className={id === selected ? "stroke-foreground" : "stroke-muted-foreground"}
          strokeWidth={0.25 * out}
        >
          <rect
            x={x - half}
            y={-y - half}
            width={half * 2}
            height={half * 2}
            fill="none"
            strokeDasharray={out}
          />
          {vx === 0 && vy === 0 ? null : (
            <line
              x1={x}
              y1={-y}
              x2={x + vx * 2}
              y2={-y - vy * 2}
              markerEnd="url(#arrow)"
              strokeWidth={0.4 * out}
            />
          )}
        </g>
      ))}
      {frame?.entities.map(({ id, nowX, nowY, half }) => (
        <g
          key={id}
          data-entity={id}
          data-touching={touching.has(id)}
          className="cursor-pointer"
          style={{
            transform: `translate(${nowX}px, ${-nowY}px)`,
            transition: playing ? `transform ${stepMilliseconds}ms linear` : undefined,
          }}
          onClick={() => select(id)}
        >
          {/* Small entities are easier to hit with a finger this way. */}
          <circle r={Math.max(half, 5)} fill="transparent" />
          <rect
            x={-half}
            y={-half}
            width={half * 2}
            height={half * 2}
            rx={0.4}
            className={touching.has(id) ? "fill-destructive/30" : "fill-(--charts-series-1)/30"}
            stroke={touching.has(id) ? "var(--destructive)" : "var(--charts-series-1)"}
            strokeWidth={(id === selected ? 0.8 : 0.25) * out}
          />
          <text
            y={-half - 1}
            fontSize={3.2 * out}
            fontWeight={id === selected ? 700 : 400}
            textAnchor="middle"
            // The outline keeps the name readable on top of an arrow.
            className="fill-foreground stroke-card [paint-order:stroke]"
            strokeWidth={0.8 * out}
          >
            {id === selected ? `Entity ${id}` : id}
          </text>
        </g>
      ))}
    </svg>
  );
}

/** Slow enough to follow a single step with the eyes. */
export const stepMilliseconds = 350;

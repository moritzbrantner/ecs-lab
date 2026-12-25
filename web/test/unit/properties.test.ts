import { expect, test } from "bun:test";
import { readFileSync } from "node:fs";
import { join } from "node:path";

import * as fc from "fast-check";

import { cornersOf } from "../../lib/boxes";
import { type Camera, type Vec3, project, viewProjection } from "../../lib/camera";
import { overlappingPairs } from "../../lib/pairs";
import { instantiateRust } from "../../lib/rust";
import { die } from "../../lib/scenes/die";
import {
  conclusionOf,
  countOwn,
  countWorkload,
  parseCommitted,
  storages,
  workloads,
} from "../../lib/benchmarks";
import {
  type Entity,
  addEntity,
  fields,
  maxEntities,
  maxSteps,
  removeEntity,
  runWorld,
  startWorld,
} from "../../lib/world";

const read = (path: string) => readFileSync(join(import.meta.dir, "../..", path));
const rust = await instantiateRust(new Uint8Array(read("public/pkg/ecs_web_demo.wasm")).buffer);
fc.configureGlobal({ seed: 20261223, numRuns: 300 });

const component = ({ min, max, step }: (typeof fields)[number]) =>
  fc.integer({ min: min / step, max: max / step }).map((value) => value * step);

/** Everything the sliders allow. */
const entities = fc
  .array(fc.record(Object.fromEntries(fields.map((field) => [field.id, component(field)]))), {
    minLength: 1,
    maxLength: maxEntities,
  })
  .map((list) => list.map((entity, index) => ({ ...entity, id: index + 1 }) as Entity));
const steps = fc.integer({ min: 0, max: maxSteps });

test("Rust accepts every world, and its pairs are exactly the boxes that overlap", () => {
  fc.assert(
    fc.property(entities, steps, (list, count) => {
      const frame = runWorld(rust, { entities: list, selected: 1, steps: count });
      const expected = frame.entities.flatMap((left, index) =>
        frame.entities
          .slice(index + 1)
          .filter(
            (right) =>
              Math.abs(left.nowX - right.nowX) <= left.half + right.half &&
              Math.abs(left.nowY - right.nowY) <= left.half + right.half,
          )
          .map((right) => [left.id, right.id]),
      );
      expect(frame.touching).toEqual(expected as [number, number][]);
      // The compute shader gets these corners instead.
      frame.entities.forEach(({ nowX, nowY, half }, index) => {
        const { min, max } = frame.bounds[index]!;
        expect([min[0]! + half, min[1]! + half]).toEqual([nowX, nowY]);
        expect([max[0]! - half, max[1]! - half]).toEqual([nowX, nowY]);
      });
    }),
  );
});

test("an entity that meets nobody moves by its velocity in every step", () => {
  fc.assert(
    fc.property(entities, steps, ([entity], count) => {
      const { entities: moved } = runWorld(rust, {
        entities: [entity!],
        selected: 1,
        steps: count,
      });
      expect(moved[0]!.nowX).toBe(entity!.x + entity!.vx * count);
      expect(moved[0]!.nowY).toBe(entity!.y + entity!.vy * count);
    }),
  );
});

test("adding and removing keeps numbers unique, one entity selected and the limits", () => {
  fc.assert(
    fc.property(fc.array(fc.tuple(fc.boolean(), fc.nat()), { maxLength: 60 }), (actions) => {
      let world = startWorld;
      for (const [adds, pick] of actions) {
        const selected = world.entities[pick % world.entities.length]!.id;
        world = adds ? addEntity(world) : removeEntity({ ...world, selected });
        const ids = world.entities.map(({ id }) => id);
        expect(new Set(ids).size).toBe(ids.length);
        expect(ids).toContain(world.selected);
        expect(ids.length).toBeGreaterThanOrEqual(1);
        expect(ids.length).toBeLessThanOrEqual(maxEntities);
      }
      runWorld(rust, world);
    }),
  );
});

test("every pair has its own bit", () => {
  fc.assert(
    fc.property(fc.integer({ min: 2, max: 64 }), fc.nat(), fc.nat(), (count, a, b) => {
      const left = a % (count - 1);
      const right = left + 1 + (b % (count - 1 - left));
      // The closed form that Rust and the shader use.
      const index = (left * (2 * count - left - 1)) / 2 + (right - left - 1);
      const words = new Uint32Array(Math.ceil((count * (count - 1)) / 64));
      words[index >>> 5] = 1 << (index & 31);
      expect(overlappingPairs(words, count)).toEqual([[left, right]]);
    }),
  );
});

const camera: fc.Arbitrary<Camera> = fc.record({
  // Random doubles are mostly tiny, so every angle would look the same.
  yaw: fc.integer({ min: -360, max: 360 }),
  pitch: fc.integer({ min: -70, max: 78 }),
  radius: fc.integer({ min: 12, max: 110 }),
  target: fc.constant<Vec3>([3, 5, -4]),
});
const near = (actual: number, wanted: number, tolerance: number) =>
  expect(Math.abs(actual - wanted)).toBeLessThan(tolerance);

test("the camera looks at its target, from its radius, with up as up", () => {
  fc.assert(
    fc.property(camera, fc.integer({ min: 4, max: 30 }), (view, aspect) => {
      const matrix = viewProjection(view, aspect / 10);
      const [x, y] = project(view.target, matrix, 1000, 1000)!;
      near(x, 500, 0.1);
      near(y, 500, 0.1);
      const [tx, ty, tz] = view.target;
      near(matrix[3]! * tx + matrix[7]! * ty + matrix[11]! * tz + matrix[15]!, view.radius, 1e-3);
      const above = project([tx, ty + 1, tz], matrix, 1000, 1000)!;
      expect(above[1]).toBeLessThan(500);
      near(above[0], 500, 0.1);
      // A right-handed view: to the right of the picture is a positive turn from the eye.
      const yaw = (view.yaw * Math.PI) / 180;
      const right = project([tx + Math.cos(yaw), ty, tz - Math.sin(yaw)], matrix, 1000, 1000)!;
      expect(right[0]).toBeGreaterThan(500);
    }),
  );
});

test("the turned box is the box Rust collides with", () => {
  for (let step = 0; step <= rust.physics_dice_demo_max_steps(); step += 1) {
    const frame = die.read(rust, step);
    const corners = cornersOf(frame.die);
    for (const wanted of frame.corners) {
      const distance = Math.min(
        ...corners.map((corner) => Math.hypot(...corner.map((value, at) => value - wanted[at]!))),
      );
      // Rust rounds positions to 1/3600.
      expect(distance).toBeLessThan(0.002);
    }
  }
});

test("the committed counts are what this build counts", () => {
  const committed = parseCommitted(read("../.performance/storage-ratchet.tsv").toString());
  expect(rust.storage_demo_fixture_count()).toBe(workloads.length);
  for (const [index, { id }] of workloads.entries()) {
    expect(countWorkload(rust, index)).toEqual(committed[id]!);
  }
});

test("the conclusion says which storage does what", () => {
  const committed = parseCommitted(read("../.performance/storage-ratchet.tsv").toString());
  expect(conclusionOf(committed["quarter-1024"]!)).toBe(
    "To move the entities, the ordered map visits them 8,192 times, each of the others 2,048 times. " +
      "Other work differs: the sparse set looks up a second component 2,048 times, " +
      "the stored query is updated 256 times, " +
      "and the archetype table moves an entity to another table 1,280 times.",
  );
  expect(conclusionOf(committed["no-match-1024"]!)).toStartWith(
    "Nothing moves. The ordered map still visits an entity 8,192 times, the others never.",
  );
  expect(conclusionOf(committed["empty"]!)).toBe("Nothing moves, so no storage visits an entity.");
});

test("movement costs each storage what its layout predicts", () => {
  fc.assert(
    fc.property(
      fc.integer({ min: 0, max: 300 }),
      fc.integer({ min: 0, max: 16 }),
      fc.integer({ min: 1, max: 64 }),
      (count, rounds, every) => {
        const counts = countOwn(rust, { churn: false, entities: count, rounds, every });
        const moving = Math.ceil(count / every);
        const visited = counts.map((storage) => storage.integration_rows_scanned);
        expect(visited).toEqual([count, moving, moving, moving].map((rows) => rows * rounds));
        expect(counts.map((storage) => storage.component_lookups)).toEqual([
          0,
          moving * rounds,
          0,
          0,
        ]);
        expect(counts.map((storage) => storage.structural_table_transitions)).toEqual([
          0,
          0,
          0,
          count + moving,
        ]);
        expect(counts.map((storage) => storage.query_cache_updates)).toEqual([0, 0, moving, 0]);
        expect(counts).toHaveLength(storages.length);
      },
    ),
    { numRuns: 100 },
  );
});

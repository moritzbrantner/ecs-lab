import type { Box } from "../boxes";
import type { Vec3 } from "../camera";
import { drawBoxes, wireOf } from "../draw";
import { formatCount } from "../format";
import { type Bounds, overlappingPairs } from "../pairs";
import { type Rust, readWords } from "../rust";
import type { Scene } from "./scene";

type Body = Box & { name: string; bounds: Bounds };
export type RoomFrame = { bodies: Body[]; words: Uint32Array; touching: string[] };

const colors: Vec3[] = [
  [0.28, 0.62, 0.88],
  [0.87, 0.58, 0.24],
  [0.54, 0.72, 0.39],
  [0.68, 0.47, 0.84],
  [0.88, 0.36, 0.49],
  [0.24, 0.72, 0.68],
  [0.83, 0.74, 0.32],
  [0.45, 0.55, 0.9],
];

const wallColor: Vec3 = [0.42, 0.44, 0.47];

function wallName([x, y, z]: Vec3) {
  if (y < 0) return "Floor";
  if (y > 20) return "Ceiling";
  if (x < 0) return "Left wall";
  if (x > 0) return "Right wall";
  return z < 0 ? "Back wall" : "Front wall";
}

function readBody(rust: Rust, index: number, step: number): Body {
  const read = (...names: (keyof Rust)[]) => names.map((name) => rust[name](index, step));
  const center = read(
    "physics_demo_position_x",
    "physics_demo_position_y",
    "physics_demo_position_z",
  ) as Vec3;
  const id = rust.physics_demo_entity_id(index, step);
  const fixed = rust.physics_demo_is_fixed(index, step) === 1;
  const name = fixed ? wallName(center) : `Body ${id + 1}`;
  return {
    name,
    center,
    half: read(
      "physics_demo_half_extent_x",
      "physics_demo_half_extent_y",
      "physics_demo_half_extent_z",
    ) as Vec3,
    orientation: read(
      "physics_demo_orientation_x",
      "physics_demo_orientation_y",
      "physics_demo_orientation_z",
      "physics_demo_orientation_w",
    ) as Box["orientation"],
    bounds: {
      min: read("physics_demo_broad_min_x", "physics_demo_broad_min_y", "physics_demo_broad_min_z"),
      max: read("physics_demo_broad_max_x", "physics_demo_broad_max_y", "physics_demo_broad_max_z"),
    },
    fixed,
    color: fixed ? wallColor : colors[id % colors.length]!,
    ...(!fixed && id % 8 === 0 && { label: name }),
  };
}

/** Three sides stay open, so that the bodies can be seen. */
const visible = ({ bodies }: RoomFrame) =>
  bodies.filter(({ name }) => !["Ceiling", "Right wall", "Front wall"].includes(name));

export const room: Scene<RoomFrame> = {
  camera: { yaw: 38, pitch: 28, radius: 66, target: [0, 7, 0] },
  gpuName: "WebGPU",
  read(rust, step) {
    const count = rust.physics_demo_body_count(step);
    const bodies = Array.from({ length: count }, (_, index) => readBody(rust, index, step));
    const words = readWords(rust.physics_demo_pair_word_count(step), (index) =>
      rust.physics_demo_pair_word(index, step),
    );
    const touching = overlappingPairs(words, count).map(
      ([left, right]) => `${bodies[left]!.name} and ${bodies[right]!.name.toLowerCase()}`,
    );
    return { bodies, words, touching };
  },
  wires: (frame) => visible(frame).map(wireOf),
  async onGpu(canvas) {
    const { draw, free } = await drawBoxes(canvas, 64);
    return { draw: (frame, camera, dark) => draw(visible(frame), camera, dark), free };
  },
  facts: ({ bodies, touching }) => [
    ["Moving bodies", String(bodies.filter(({ fixed }) => !fixed).length)],
    [
      "Pairs whose boxes overlap",
      `${touching.length} of ${formatCount((bodies.length * (bodies.length - 1)) / 2)}`,
    ],
  ],
};

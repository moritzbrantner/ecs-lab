import type { Box } from "../boxes";
import type { Vec3 } from "../camera";
import { drawBoxes, wireOf } from "../draw";
import type { Rust } from "../rust";
import type { Scene } from "./scene";

export type DieFrame = {
  die: Box;
  /** The corners Rust itself uses for collisions. */
  corners: Vec3[];
  spin: Vec3;
  touching: number;
  impulse: number;
};

const floor: Box = {
  center: [0, -0.05, 0],
  half: [7, 0.05, 7],
  orientation: [0, 0, 0, 1],
  fixed: true,
  color: [0.42, 0.44, 0.47],
};

export const die: Scene<DieFrame> = {
  camera: { yaw: 34, pitch: 24, radius: 21, target: [0, 1.5, 0] },
  gpuName: "WebGPU",
  read(rust, step) {
    const read = (...names: (keyof Rust)[]) => names.map((name) => rust[name](step));
    return {
      die: {
        center: read(
          "physics_dice_demo_center_x",
          "physics_dice_demo_center_y",
          "physics_dice_demo_center_z",
        ) as Vec3,
        half: [1, 1, 1],
        orientation: read(
          "physics_dice_demo_orientation_x",
          "physics_dice_demo_orientation_y",
          "physics_dice_demo_orientation_z",
          "physics_dice_demo_orientation_w",
        ) as Box["orientation"],
        fixed: false,
        color: [0.87, 0.58, 0.24],
      },
      corners: Array.from({ length: 8 }, (_, corner): Vec3 => [
        rust.physics_dice_demo_vertex_x(corner, step),
        rust.physics_dice_demo_vertex_y(corner, step),
        rust.physics_dice_demo_vertex_z(corner, step),
      ]),
      spin: read(
        "physics_dice_demo_angular_velocity_x",
        "physics_dice_demo_angular_velocity_y",
        "physics_dice_demo_angular_velocity_z",
      ) as Vec3,
      touching: rust.physics_dice_demo_contact_vertices(step),
      impulse: rust.physics_dice_demo_normal_impulse(step),
    };
  },
  wires: (frame) => [wireOf(floor), { corners: frame.corners, fixed: false }],
  async onGpu(canvas) {
    const { draw, free } = await drawBoxes(canvas, 2);
    return { draw: (frame, camera, dark) => draw([floor, frame.die], camera, dark), free };
  },
  facts: ({ spin, touching, impulse }) => [
    ["Spin", `${Math.hypot(...spin).toFixed(2)} rad/s`],
    ["Corners on the floor", String(touching)],
    ["Push from the floor", impulse.toFixed(2)],
  ],
};

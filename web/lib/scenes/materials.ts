import type { Rust } from "../rust";

const names = ["Elastic", "Bouncy", "Balanced", "Damped", "High friction", "Dead stop"];
/** Height of the center when a body lies on the floor. */
export const restHeight = 1;

export type Trace = {
  name: string;
  restitution: number;
  friction: number;
  /** Distance slid and height for every step. */
  points: { x: number; y: number }[];
  /** Greatest height after the first touch of the floor. */
  rebound: number;
};

export function readTraces(rust: Rust): Trace[] {
  const steps = rust.physics_material_demo_max_steps();
  return Array.from({ length: rust.physics_material_demo_count() }, (_, body) => {
    const start = rust.physics_material_demo_position_x(body, 0);
    const points = Array.from({ length: steps + 1 }, (__, step) => ({
      x: rust.physics_material_demo_position_x(body, step) - start,
      y: rust.physics_material_demo_position_y(body, step),
    }));
    const landed = points.findIndex(({ y }) => y <= restHeight + 0.08);
    return {
      name: names[body] ?? `Material ${body + 1}`,
      restitution: rust.physics_material_demo_restitution_milli(body) / 1000,
      friction: rust.physics_material_demo_friction_milli(body) / 1000,
      points,
      rebound: Math.max(...points.slice(landed).map(({ y }) => y)),
    };
  });
}

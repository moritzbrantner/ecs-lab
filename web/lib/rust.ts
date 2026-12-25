import { base } from "./repository";

/** Everything the site uses from `crates/web-demo`, a plain WebAssembly module of number functions. */
const names = [
  "interactive_clear",
  "interactive_push_entity",
  "interactive_position_x",
  "interactive_position_y",
  "interactive_pair_word_count",
  "interactive_pair_word",
  "physics_demo_max_steps",
  "physics_demo_body_count",
  "physics_demo_entity_id",
  "physics_demo_position_x",
  "physics_demo_position_y",
  "physics_demo_position_z",
  "physics_demo_half_extent_x",
  "physics_demo_half_extent_y",
  "physics_demo_half_extent_z",
  "physics_demo_orientation_x",
  "physics_demo_orientation_y",
  "physics_demo_orientation_z",
  "physics_demo_orientation_w",
  "physics_demo_broad_min_x",
  "physics_demo_broad_min_y",
  "physics_demo_broad_min_z",
  "physics_demo_broad_max_x",
  "physics_demo_broad_max_y",
  "physics_demo_broad_max_z",
  "physics_demo_is_fixed",
  "physics_demo_pair_word_count",
  "physics_demo_pair_word",
  "physics_tower_demo_max_steps",
  "physics_tower_demo_body_count",
  "physics_tower_demo_body_role",
  "physics_tower_demo_vertex_x",
  "physics_tower_demo_vertex_y",
  "physics_tower_demo_vertex_z",
  "physics_tower_demo_spinning_bodies",
  "physics_tower_demo_contact_pairs",
  "physics_dice_demo_max_steps",
  "physics_dice_demo_center_x",
  "physics_dice_demo_center_y",
  "physics_dice_demo_center_z",
  "physics_dice_demo_vertex_x",
  "physics_dice_demo_vertex_y",
  "physics_dice_demo_vertex_z",
  "physics_dice_demo_orientation_x",
  "physics_dice_demo_orientation_y",
  "physics_dice_demo_orientation_z",
  "physics_dice_demo_orientation_w",
  "physics_dice_demo_angular_velocity_x",
  "physics_dice_demo_angular_velocity_y",
  "physics_dice_demo_angular_velocity_z",
  "physics_dice_demo_contact_vertices",
  "physics_dice_demo_normal_impulse",
  "physics_material_demo_count",
  "physics_material_demo_max_steps",
  "physics_material_demo_restitution_milli",
  "physics_material_demo_friction_milli",
  "physics_material_demo_position_x",
  "physics_material_demo_position_y",
  "storage_demo_fixture_count",
  "storage_demo_run_fixture",
  "storage_demo_run_motion",
  "storage_demo_run_churn",
  "storage_demo_count",
] as const;

export type Rust = Record<(typeof names)[number], (...values: number[]) => number>;

export async function instantiateRust(bytes: ArrayBuffer): Promise<Rust> {
  const { instance } = await WebAssembly.instantiate(bytes);
  const missing = names.filter((name) => typeof instance.exports[name] !== "function");
  if (missing.length > 0) throw new Error(`The WebAssembly module lacks ${missing.join(", ")}.`);
  return instance.exports as unknown as Rust;
}

let loading: Promise<Rust> | undefined;

/** Fetched once for all pages. A failed download can be tried again. */
export function loadRust(): Promise<Rust> {
  loading ??= download().catch((cause) => {
    loading = undefined;
    throw cause;
  });
  return loading;
}

async function download() {
  const response = await fetch(`${base}/pkg/ecs_web_demo.wasm`).catch(() => {
    throw new Error("The WebAssembly module did not load. Check the connection.");
  });
  if (!response.ok) throw new Error(`The WebAssembly module did not load (${response.status}).`);
  return instantiateRust(await response.arrayBuffer());
}

/** Reads a list of 32 bit words that Rust hands out one by one. */
export const readWords = (count: number, word: (index: number) => number) =>
  Uint32Array.from({ length: count }, (_, index) => word(index));

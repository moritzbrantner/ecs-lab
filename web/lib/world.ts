import { type Bounds, overlappingPairs } from "./pairs";
import { type Rust, readWords } from "./rust";

/** The components of one entity. */
export type Entity = {
  id: number;
  x: number;
  y: number;
  vx: number;
  vy: number;
  half: number;
  mass: number;
  restitution: number;
  friction: number;
};

export type Field = Exclude<keyof Entity, "id">;

export const fields: { id: Field; label: string; min: number; max: number; step: number }[] = [
  { id: "x", label: "Position x", min: -30, max: 30, step: 1 },
  { id: "y", label: "Position y", min: -20, max: 20, step: 1 },
  { id: "vx", label: "Velocity x", min: -4, max: 4, step: 1 },
  { id: "vy", label: "Velocity y", min: -4, max: 4, step: 1 },
  { id: "half", label: "Half width", min: 1, max: 5, step: 1 },
  { id: "mass", label: "Mass", min: 1, max: 10, step: 1 },
  { id: "restitution", label: "Bounce", min: 0, max: 1000, step: 100 },
  { id: "friction", label: "Friction", min: 0, max: 1000, step: 100 },
];

/** Rust counts bounce and friction in thousandths. */
export const showField = (id: Field, value: number) =>
  scaleOf(id) === 1
    ? String(value)
    : new Intl.NumberFormat("en", { minimumFractionDigits: 1 }).format(value / scaleOf(id));

export const scaleOf = (id: Field) => (id === "restitution" || id === "friction" ? 1000 : 1);

/** The three components that Rust stores for an entity, and the values in each. */
export const components: { label: string; note: string; values: [Field, string][] }[] = [
  {
    label: "Position",
    note: "at the start",
    values: [
      ["x", "x"],
      ["y", "y"],
    ],
  },
  {
    label: "Velocity",
    note: "units per step",
    values: [
      ["vx", "x"],
      ["vy", "y"],
    ],
  },
  {
    label: "Body",
    note: "size, mass and material",
    values: [
      ["half", "Half width"],
      ["mass", "Mass"],
      ["restitution", "Bounce"],
      ["friction", "Friction"],
    ],
  },
];

export const maxEntities = 24;
export const maxSteps = 8;

export type World = { entities: Entity[]; selected: number; steps: number };

export const startWorld: World = {
  entities: [
    { id: 1, x: -12, y: 0, vx: 3, vy: 1, half: 4, mass: 1, restitution: 1000, friction: 0 },
    { id: 2, x: 12, y: 0, vx: -3, vy: -1, half: 4, mass: 3, restitution: 0, friction: 1000 },
    { id: 3, x: 0, y: 14, vx: 0, vy: -2, half: 3, mass: 2, restitution: 500, friction: 500 },
  ],
  selected: 1,
  steps: 4,
};

/** Spreads new entities over a grid with different speeds, sizes and materials. */
function newEntity(id: number): Entity {
  const slot = id - 1;
  const speeds = [-2, -1, 1, 2];
  return {
    id,
    x: -24 + (slot % 4) * 16,
    y: -8 + (Math.floor(slot / 4) % 3) * 8,
    vx: speeds[slot % 4]!,
    vy: speeds[(slot + 1) % 4]!,
    half: 2 + (slot % 3),
    mass: 1 + (slot % 3),
    restitution: (slot % 3) * 500,
    friction: ((slot + 1) % 3) * 500,
  };
}

export function addEntity(world: World): World {
  if (world.entities.length >= maxEntities) return world;
  const entity = newEntity(Math.max(...world.entities.map(({ id }) => id)) + 1);
  return { ...world, entities: [...world.entities, entity], selected: entity.id };
}

export function removeEntity(world: World): World {
  if (world.entities.length <= 1) return world;
  const index = world.entities.findIndex(({ id }) => id === world.selected);
  const entities = world.entities.filter(({ id }) => id !== world.selected);
  return { ...world, entities, selected: entities[Math.min(index, entities.length - 1)]!.id };
}

export const setField = (world: World, field: Field, value: number): World => ({
  ...world,
  entities: world.entities.map((entity) =>
    entity.id === world.selected ? { ...entity, [field]: value } : entity,
  ),
});

export type WorldFrame = {
  entities: (Entity & { nowX: number; nowY: number })[];
  /** Ids of entities that overlap after the last step. */
  touching: [number, number][];
  words: Uint32Array;
  bounds: Bounds[];
};

/** Hands the components to Rust and reads where everything is after the steps. */
export function runWorld(rust: Rust, { entities, steps }: World): WorldFrame {
  rust.interactive_clear();
  for (const { id, x, y, vx, vy, half, mass, restitution, friction } of entities) {
    if (!rust.interactive_push_entity(id, x, y, vx, vy, half, mass, restitution, friction)) {
      throw new Error(`Rust did not accept entity ${id}.`);
    }
  }
  const moved = entities.map((entity, index) => ({
    ...entity,
    nowX: rust.interactive_position_x(index, steps),
    nowY: rust.interactive_position_y(index, steps),
  }));
  const words = readWords(rust.interactive_pair_word_count(steps), (index) =>
    rust.interactive_pair_word(index, steps),
  );
  return {
    entities: moved,
    words,
    touching: overlappingPairs(words, moved.length).map(([left, right]) => [
      moved[left]!.id,
      moved[right]!.id,
    ]),
    bounds: moved.map(({ nowX, nowY, half }) => ({
      min: [nowX - half, nowY - half, -0.5],
      max: [nowX + half, nowY + half, 0.5],
    })),
  };
}

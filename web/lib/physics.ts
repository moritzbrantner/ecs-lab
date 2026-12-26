import type { Rust } from "./rust";
import { die } from "./scenes/die";
import { room } from "./scenes/room";
import { tower } from "./scenes/tower";

type Entry = {
  id: string;
  label: string;
  title: string;
  description: string;
  steps(rust: Rust): number;
};

export const physicsScenes = [
  {
    id: "room",
    label: "Room",
    title: "48 bodies in a closed room",
    description:
      "Bodies that meet have to push each other, but only a few of all possible pairs are ever close enough. They differ in size, mass, bounce, friction and spin. The front, the right wall and the ceiling are there but not drawn.",
    steps: (rust) => rust.physics_demo_max_steps(),
    scene: room,
  },
  {
    id: "tower",
    label: "Tower",
    title: "A heavy ball hits a tower",
    description:
      "Thirty blocks stand still until the ball arrives. Every block that spins was hit.",
    steps: (rust) => rust.physics_tower_demo_max_steps(),
    scene: tower,
  },
  {
    id: "die",
    label: "Die",
    title: "A tilted die starts to spin",
    description:
      "It falls without any spin. The floor pushes against one corner, away from the center, and turns it.",
    steps: (rust) => rust.physics_dice_demo_max_steps(),
    scene: die,
  },
  {
    id: "materials",
    label: "Materials",
    title: "Six materials, same throw",
    description:
      "The more bounce, the higher a body jumps back. With enough friction it stops where it lands. Mass, shape and start are the same.",
    steps: (rust) => rust.physics_material_demo_max_steps(),
  },
] as const satisfies (Entry & { scene?: unknown })[];

export type PhysicsScene = (typeof physicsScenes)[number];

export const physicsSceneOf = (id: string | null): PhysicsScene =>
  physicsScenes.find((scene) => scene.id === id) ?? physicsScenes[0];

/** Every scene used to be a section of one long page. */
export const formerAnchors: Record<string, PhysicsScene["id"]> = {
  "#tower-impact": "tower",
  "#tumbling-dice": "die",
  "#material-response": "materials",
};

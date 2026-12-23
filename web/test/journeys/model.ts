import { type SnapshotFrom, setup } from "xstate";

/**
 * What a visitor can do and what they must then see, written by hand. It imports
 * nothing from the site, so a wrong page cannot make its own expectation wrong.
 */

type Scene = "Room" | "Tower" | "Die" | "Materials";

/** One entry of the browser history. */
export type Place =
  | { page: "world" }
  | { page: "physics"; scene: Scene; step: number }
  | { page: "storage"; workload: string };

export const scenes: Record<Scene, { id?: string; heading: string; steps: number }> = {
  Room: { heading: "48 bodies in a closed room", steps: 600 },
  Tower: { id: "tower", heading: "A heavy ball hits a tower", steps: 480 },
  Die: { id: "die", heading: "A tilted die starts to spin", steps: 360 },
  Materials: { id: "materials", heading: "Six materials, same throw", steps: 600 },
};

const usual = "1,024 entities, every 4th moving";
/** Three of the workloads, and how often the stored query is updated in them. */
export const workloads: Record<string, { id?: string; updates: string }> = {
  [usual]: { updates: "256" },
  "128 entities that lose and regain components": { id: "churn-128", updates: "1,664" },
  "Your own": { id: "own", updates: "250" },
};

export function addressOf(place: Place): string {
  const search = new URLSearchParams();
  if (place.page === "physics") {
    const { id } = scenes[place.scene];
    if (id) search.set("scene", id);
    if (place.step > 0) search.set("step", String(place.step));
  }
  if (place.page === "storage") {
    const { id } = workloads[place.workload]!;
    if (id) search.set("workload", id);
  }
  const path = { world: "/", physics: "/physics/", storage: "/benchmarks/" }[place.page];
  return path + (search.size > 0 ? `?${search}` : "");
}

/** The world is not part of the address, so it starts anew whenever the page opens. */
type World = { entities: number; steps: number };
const freshWorld: World = { entities: 3, steps: 4 };

export type Event =
  | { type: "OPEN"; link: "World" | "Physics" | "Benchmarks" }
  | { type: "SCENE"; scene: Scene }
  | { type: "WORKLOAD"; workload: string }
  | { type: "BACK" | "FORWARD" | "RELOAD" }
  | { type: "STEP" | "REWIND" }
  | { type: "ADD" | "REMOVE" | "MOVE" | "RESET" };

export const events: Event[] = [
  { type: "OPEN", link: "World" },
  { type: "OPEN", link: "Physics" },
  { type: "OPEN", link: "Benchmarks" },
  ...(Object.keys(scenes) as Scene[]).map((scene) => ({ type: "SCENE", scene }) as const),
  ...Object.keys(workloads).map((workload) => ({ type: "WORKLOAD", workload }) as const),
  { type: "BACK" },
  { type: "FORWARD" },
  { type: "RELOAD" },
  { type: "STEP" },
  { type: "REWIND" },
  { type: "ADD" },
  { type: "REMOVE" },
  { type: "MOVE" },
  { type: "RESET" },
];

/** Longest history the model follows. */
const depth = 4;

type Context = { history: Place[]; at: number; world: World };
const placeIn = ({ history, at }: Context) => history[at]!;

function visit(context: Context, to: Place): Context {
  if (addressOf(to) === addressOf(placeIn(context))) return context;
  const history = [...context.history.slice(0, context.at + 1), to];
  return { history, at: history.length - 1, world: freshWorld };
}

function next(context: Context, event: Event): Context | undefined {
  const { history, at, world } = context;
  const here = placeIn(context);
  const change = (changed: Partial<World>): Context | undefined =>
    here.page === "world" ? { ...context, world: { ...world, ...changed } } : undefined;
  /** Steps rewrite the current entry instead of adding one. */
  const goTo = (step: number): Context | undefined =>
    here.page === "physics" && step >= 0 && step <= 1
      ? { ...context, history: history.with(at, { ...here, step }) }
      : undefined;
  switch (event.type) {
    case "OPEN":
      return visit(
        context,
        {
          World: { page: "world" } as const,
          Physics: { page: "physics", scene: "Room", step: 0 } as const,
          Benchmarks: { page: "storage", workload: usual } as const,
        }[event.link],
      );
    case "SCENE":
      return here.page === "physics" && here.scene !== event.scene
        ? visit(context, { page: "physics", scene: event.scene, step: 0 })
        : undefined;
    case "WORKLOAD":
      // Choosing the chosen option of a menu changes nothing, so a visitor cannot do it.
      return here.page === "storage" && here.workload !== event.workload
        ? visit(context, { page: "storage", workload: event.workload })
        : undefined;
    case "BACK":
      return at > 0 ? { history, at: at - 1, world: freshWorld } : undefined;
    case "FORWARD":
      return at + 1 < history.length ? { history, at: at + 1, world: freshWorld } : undefined;
    case "RELOAD":
      return { ...context, world: freshWorld };
    case "STEP":
      return here.page === "physics" ? goTo(here.step + 1) : undefined;
    case "REWIND":
      return goTo(0);
    case "ADD":
      return world.entities < 4 ? change({ entities: world.entities + 1 }) : undefined;
    case "REMOVE":
      return world.entities > 2 ? change({ entities: world.entities - 1 }) : undefined;
    case "MOVE":
      return world.steps < 5 ? change({ steps: world.steps + 1 }) : undefined;
    case "RESET":
      return change(freshWorld);
  }
}

const site = setup({ types: { context: {} as Context, events: {} as Event } });

export const machine = site.createMachine({
  context: { history: [{ page: "world" }], at: 0, world: freshWorld },
  on: {
    "*": {
      guard: ({ context, event }) => (next(context, event)?.history.length ?? depth + 1) <= depth,
      actions: site.assign(({ context, event }) => next(context, event)!),
    },
  },
});

export type State = SnapshotFrom<typeof machine>;
export const placeOf = (state: State) => placeIn(state.context);
export const worldOf = (state: State) => state.context.world;
/** What the visitor sees, without the history behind it. */
export function screenOf(state: State): string {
  const { entities, steps } = worldOf(state);
  const place = placeOf(state);
  return addressOf(place) + (place.page === "world" ? ` ${entities} entities, ${steps} steps` : "");
}

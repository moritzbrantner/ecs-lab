import { initialTransition, transition } from "xstate";

import { type Event, type State, events, machine, screenOf } from "./model";

export function name(event: Event): string {
  switch (event.type) {
    case "OPEN":
      return `open ${event.link}`;
    case "SCENE":
      return `show ${event.scene}`;
    case "WORKLOAD":
      return `choose ${event.workload}`;
    default:
      return event.type.toLowerCase();
  }
}

const pair = (state: State, event: Event) => `${screenOf(state)} | ${name(event)}`;
const start = initialTransition(machine)[0];
const key = (state: State) => JSON.stringify(state.context);

const known = new Map<string, { event: Event; next: State }[]>();
function moves(state: State) {
  let found = known.get(key(state));
  if (!found) {
    found = events
      .filter((event) => state.can(event))
      .map((event) => ({ event, next: transition(machine, state, event)[0] }));
    known.set(key(state), found);
  }
  return found;
}

function routeToNew(from: State, covered: Set<string>): Event[] | undefined {
  const queue: { state: State; route: Event[] }[] = [{ state: from, route: [] }];
  const visited = new Set([key(from)]);
  for (const { state, route } of queue) {
    for (const { event, next } of moves(state)) {
      if (!covered.has(pair(state, event))) return [...route, event];
      if (visited.has(key(next))) continue;
      visited.add(key(next));
      queue.push({ state: next, route: [...route, event] });
    }
  }
  return undefined;
}

/** Journeys that together do everything possible on every screen at least once. */
export function planJourneys(length = 25): { journeys: Event[][]; pairs: Set<string> } {
  const pairs = new Set<string>();
  const journeys: Event[][] = [];
  for (;;) {
    let state: State = start;
    const journey: Event[] = [];
    while (journey.length < length) {
      const route = routeToNew(state, pairs);
      if (!route) break;
      for (const event of route) {
        pairs.add(pair(state, event));
        state = transition(machine, state, event)[0];
        journey.push(event);
      }
    }
    if (journey.length === 0) return { journeys, pairs };
    journeys.push(journey);
  }
}

export { start };

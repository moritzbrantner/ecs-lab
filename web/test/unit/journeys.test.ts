import { expect, test } from "bun:test";

import { events, scenes, workloads } from "../journeys/model";
import { name, planJourneys } from "../journeys/plan";

test("the journeys reach every screen and use every action", () => {
  const { journeys, pairs } = planJourneys();
  const covered = [...pairs].map((pair) => pair.split(" | ") as [string, string]);
  const reached = (path: string) =>
    new Set(covered.map(([screen]) => screen).filter((screen) => screen.startsWith(path))).size;
  // Two to four entities at the fourth or fifth step.
  expect(reached("/ ")).toBe(3 * 2);
  // Every scene at its first and second step.
  expect(reached("/physics/")).toBe(Object.keys(scenes).length * 2);
  expect(reached("/benchmarks/")).toBe(Object.keys(workloads).length);
  expect(new Set(covered.map(([, action]) => action))).toEqual(new Set(events.map(name)));
  expect(journeys.length).toBeLessThan(15);
});

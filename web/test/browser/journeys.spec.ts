import { type Page, expect, test } from "@playwright/test";
import { transition } from "xstate";

import {
  type Event,
  type State,
  addressOf,
  machine,
  placeOf,
  scenes,
  workloads,
  worldOf,
} from "../journeys/model";
import { name, planJourneys, start } from "../journeys/plan";

const { journeys } = planJourneys();

const button = (page: Page, label: string | RegExp) =>
  page.getByRole("main").getByRole("button", { name: label, exact: true });

async function act(page: Page, event: Event) {
  switch (event.type) {
    case "OPEN": {
      const menu = page.getByRole("button", { name: "Menu" });
      if (await menu.isVisible()) await menu.click();
      return page.getByRole("link", { name: event.link, exact: true }).first().click();
    }
    case "SCENE":
      return button(page, event.scene).click();
    case "WORKLOAD":
      return page.getByLabel("Workload", { exact: true }).selectOption(event.workload);
    case "BACK":
      return page.goBack();
    case "FORWARD":
      return page.goForward();
    case "RELOAD":
      return page.reload();
    case "STEP":
      return button(page, "Forward").click();
    case "REWIND":
    case "RESET":
      return button(page, "Reset").click();
    case "ADD":
      return button(page, "Add entity").click();
    case "REMOVE":
      return button(page, /^Remove entity/).click();
    case "MOVE":
      return button(page, "One step").click();
  }
}

async function expectState(page: Page, state: State) {
  const place = placeOf(state);
  await expect(page).toHaveURL(
    (url) => url.pathname + url.search === `/ecs-lab${addressOf(place)}`,
  );
  const heading = page.getByRole("heading", { level: 1 });
  const status = page.getByRole("status");
  switch (place.page) {
    case "world": {
      const { entities, steps } = worldOf(state);
      await expect(heading).toHaveText("Change components, and Rust moves the entities");
      await expect(page.getByRole("row", { name: /^Entity \d/ })).toHaveCount(entities);
      await expect(page.locator("[data-entity]")).toHaveCount(entities);
      await expect(page.getByRole("slider", { name: "Physics steps" })).toHaveAttribute(
        "aria-valuenow",
        String(steps),
      );
      return expect(status.first()).toHaveText(/overlap/i);
    }
    case "physics": {
      const { heading: title, steps } = scenes[place.scene];
      await expect(heading).toHaveText(title);
      await expect(
        page.getByRole("group", { name: "Scene" }).locator("[aria-pressed=true]"),
      ).toHaveText(place.scene);
      const playback = page.getByRole("region", { name: "Playback" });
      await expect(playback).toContainText(`${place.step} of ${steps},`);
      if (place.scene === "Materials") {
        return expect(page.getByRole("img", { name: /^Path of/ })).toHaveCount(6);
      }
      return expect(page.locator("[data-renderer]")).toHaveText(
        place.scene === "Tower" ? "Drawn by Rust and wgpu" : "Drawn by WebGPU",
      );
    }
    case "storage": {
      await expect(heading).toHaveText("The same work, stored in four ways");
      await expect(page.getByLabel("Workload", { exact: true }).locator(":checked")).toHaveText(
        place.workload,
      );
      const chart = page.getByRole("region", { name: "Updates of the stored query" });
      return expect(chart.getByRole("listitem")).toHaveText([
        "Ordered map0",
        "Sparse set0",
        `Sparse set with stored query${workloads[place.workload]!.updates}`,
        "Archetype table0",
      ]);
    }
  }
}

test.describe.configure({ mode: "parallel" });

for (const [index, journey] of journeys.entries()) {
  test(`journey ${index + 1} of ${journeys.length}`, async ({ page }) => {
    const problems: string[] = [];
    page.on("pageerror", (error) => problems.push(error.message));
    await page.goto("./");
    let state: State = start;
    await expectState(page, state);
    for (const event of journey) {
      state = transition(machine, state, event)[0];
      await test.step(name(event), async () => {
        await act(page, event);
        await expectState(page, state);
      });
    }
    expect(problems).toEqual([]);
  });
}

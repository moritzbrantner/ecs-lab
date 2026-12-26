import { type Page, expect, test } from "@playwright/test";

const problems = new WeakMap<Page, string[]>();

test.beforeEach(({ page }) => {
  const found: string[] = [];
  problems.set(page, found);
  page.on("pageerror", (error) => found.push(error.message));
  page.on("console", (message) => {
    if (message.type() === "error") found.push(message.text());
  });
});

test.afterEach(async ({ page }) => {
  expect(problems.get(page)).toEqual([]);
  const overflow = await page.evaluate(
    () => document.documentElement.scrollWidth - document.documentElement.clientWidth,
  );
  expect(overflow).toBeLessThanOrEqual(0);
});

const stage = (page: Page) => page.getByRole("application");
const shoot = async (page: Page) => (await stage(page).screenshot()).toString("base64");

/**
 * Share of pixels in which two pictures differ, or share that is not background with one picture.
 * Shadows of buttons beside the scene reach into it, which changes pixels slightly. The outer
 * rows depend on how the browser rounds the scroll position.
 */
const difference = (page: Page, ...pictures: string[]) =>
  page.evaluate(async (images) => {
    const [first, second] = await Promise.all(
      images.map(async (image) => {
        const blob = await (await fetch(`data:image/png;base64,${image}`)).blob();
        const bitmap = await createImageBitmap(blob);
        const context = new OffscreenCanvas(bitmap.width, bitmap.height).getContext("2d")!;
        context.drawImage(bitmap, 0, 0);
        return context.getImageData(0, 0, bitmap.width, bitmap.height);
      }),
    );
    const { data, width, height } = first!;
    const background = (10 * width + 10) * 4;
    let different = 0;
    for (let at = 0; at < data.length; at += 4) {
      const row = Math.floor(at / 4 / width);
      if (row < 10 || row >= height - 10) continue;
      const other = [0, 1, 2].map((channel) =>
        second ? second.data[at + channel]! : data[background + channel]!,
      );
      if (other.some((value, channel) => Math.abs(value - data[at + channel]!) > 24))
        different += 1;
    }
    return different / (data.length / 4);
  }, pictures);

const drawn = async (page: Page) => difference(page, await shoot(page));
const changeSince = async (page: Page, before: string) =>
  difference(page, before, await shoot(page));

test("every page names this lab in its tab and its link preview", async ({ page }) => {
  for (const [path, title] of [
    ["./", "World · ECS Lab"],
    ["physics/", "Physics · ECS Lab"],
    ["benchmarks/", "Benchmarks · ECS Lab"],
  ] as const) {
    await page.goto(path);
    await expect(page).toHaveTitle(title);
    await expect(page.locator('meta[property="og:image"]')).toHaveAttribute(
      "content",
      "https://moritzbrantner.github.io/ui/previews/ecs-lab.png",
    );
    await expect(page.locator('link[rel="icon"]')).toHaveAttribute("href", /^data:image\/svg/);
  }
});

test("changing a component moves the entity, and touching entities are named", async ({ page }) => {
  await page.goto("./");
  await expect(page.getByRole("status").first()).toHaveText(
    "No entities overlap after these steps",
  );
  const steps = page.getByRole("slider", { name: "Physics steps" });
  await steps.focus();
  await page.keyboard.press("Home");
  await page.locator('[data-entity="3"]').click();
  await expect(page.getByRole("heading", { name: "Entity 3", exact: true })).toBeVisible();
  const height = page.getByRole("slider", { name: "Position y" });
  await height.focus();
  for (let press = 0; press < 14; press += 1) await page.keyboard.press("ArrowLeft");
  const row = page.getByRole("row", { name: /^Entity 3/ });
  await expect(row.getByRole("cell").last()).toHaveText("0, 0");
  await expect(page.getByRole("status").first()).toHaveText(
    "No entities overlap after these steps",
  );
  // Eight to the right, its edge meets the edge of entity 2, half widths 3 and 4 away from 12.
  const across = page.getByRole("slider", { name: "Position x" });
  await across.focus();
  for (let press = 0; press < 5; press += 1) await page.keyboard.press("ArrowRight");
  await expect(page.getByRole("status").first()).toHaveText(
    "Overlapping after these steps: 2 and 3",
  );
  await expect(page.locator('[data-touching="true"]')).toHaveCount(2);
});

test("a typed value moves the entity, and a value out of range is explained", async ({ page }) => {
  await page.goto("./");
  const row = page.getByRole("row", { name: /^Entity 1/ });
  const across = page.getByRole("spinbutton", { name: "Position x" });
  await expect(row.getByRole("cell").last()).toHaveText("-13, 3");
  await across.fill("-30");
  await expect(row.getByRole("cell").nth(1)).toHaveText("-30");
  await across.fill("99");
  await expect(page.getByText("Only -30 to 30")).toBeVisible();
  await expect(row.getByRole("cell").nth(1)).toHaveText("-30");
  await across.press("Enter");
  await expect(across).toHaveValue("30");
  await expect(page.getByText("Only -30 to 30")).toHaveCount(0);
  const bounce = page.getByRole("spinbutton", { name: "Bounce" });
  await bounce.fill("0.25");
  await expect(row.getByRole("cell").nth(7)).toHaveText("0.25");
  await bounce.blur();
  // The fastest way out of the usual picture. It then shows more of the world.
  await page.getByRole("spinbutton", { name: "Velocity x" }).fill("4");
  await page.getByRole("slider", { name: "Physics steps" }).focus();
  await page.keyboard.press("End");
  await expect(row.getByRole("cell").last()).toHaveText(/^62, /);
  const picture = (await page.getByRole("img", { name: /^The world/ }).boundingBox())!;
  const entity = (await page.locator('[data-entity="1"] rect').boundingBox())!;
  expect(entity.x + entity.width).toBeLessThanOrEqual(picture.x + picture.width);
});

test("the world runs, pauses, and stops at the last step", async ({ page }) => {
  await page.goto("./");
  const steps = page.getByRole("slider", { name: "Physics steps" });
  await steps.focus();
  await page.keyboard.press("Home");
  await page.getByRole("button", { name: "Run" }).click();
  // Eight steps take almost three seconds, so the last one is still ahead.
  await page.getByRole("button", { name: "Pause" }).click();
  await expect(page.getByRole("button", { name: "Run" })).toBeVisible();
  await expect(steps).not.toHaveAttribute("aria-valuenow", "8");
  await page.getByRole("button", { name: "Run" }).click();
  await expect(steps).toHaveAttribute("aria-valuenow", "8");
  await expect(page.getByRole("button", { name: "Run" })).toBeVisible();
  await page.emulateMedia({ reducedMotion: "reduce" });
  await page.getByRole("button", { name: "Reset" }).click();
  await page.getByRole("button", { name: "Run" }).click();
  await expect(steps).toHaveAttribute("aria-valuenow", "8");
});

test("a removed entity and a changed world come back with undo", async ({ page }) => {
  await page.goto("./");
  const rows = page.getByRole("row", { name: /^Entity \d/ });
  await page.getByRole("button", { name: "Entity 2", exact: true }).click();
  await page.getByRole("button", { name: "Remove entity 2" }).click();
  await expect(rows).toHaveCount(2);
  await page.getByRole("button", { name: "Undo" }).click();
  await expect(rows).toHaveCount(3);
  await expect(page.getByRole("heading", { name: "Entity 2", exact: true })).toBeVisible();
  await page.getByRole("button", { name: "Add entity" }).click();
  await page.getByRole("button", { name: "Reset" }).click();
  await expect(rows).toHaveCount(3);
  await page.getByRole("button", { name: "Undo" }).click();
  await expect(rows).toHaveCount(4);
  await expect(page.getByRole("button", { name: "Undo" })).toHaveCount(0);
});

test("the picture stays in view while a component is changed", async ({ page }) => {
  await page.goto("./");
  await page.getByRole("spinbutton", { name: "Position x" }).focus();
  await expect(page.getByRole("img", { name: /^The world/ })).toBeInViewport({ ratio: 0.9 });
});

test("the GPU finds the same pairs as Rust in the world and in the room", async ({ page }) => {
  const same = page.getByRole("status").filter({ hasText: "The GPU finds the same pairs" });
  await page.goto("?webgpu=1");
  await expect(same).toBeVisible();
  await page.getByRole("button", { name: "Add entity" }).click();
  await expect(same).toBeVisible();
  await page.goto("physics/?step=200&webgpu=1");
  await expect(same).toBeVisible();
  await page.getByText("Overlapping pairs").click();
  const count = await page
    .getByRole("list", { name: "Overlapping pairs" })
    .getByRole("listitem")
    .count();
  expect(count).toBeGreaterThan(10);
  await expect(page.getByLabel("This step")).toContainText(`Pairs whose boxes overlap${count}`);
});

for (const scene of ["room", "tower", "die"]) {
  test(`the ${scene} runs, stops and can be looked at from all sides`, async ({ page }) => {
    await page.goto(`physics/?scene=${scene}`);
    await expect(page.locator("[data-renderer]")).toHaveText(/WebGPU|wgpu/);
    const before = await shoot(page);
    expect(await drawn(page)).toBeGreaterThan(0.01);

    const playback = page.getByRole("region", { name: "Playback" });
    await playback.getByRole("button", { name: "Run" }).click();
    await expect(playback).toContainText(/Step([3-9]\d|\d{3}) of/);
    await playback.getByRole("button", { name: "Pause" }).click();
    await expect(page).toHaveURL(/step=\d+/);
    const after = await shoot(page);
    expect(await difference(page, before, after)).toBeGreaterThan(0.002);
    // A paused scene stays as it is, also after the page is opened again.
    await page.reload();
    await expect(page.locator("[data-renderer]")).toHaveText(/WebGPU|wgpu/);
    await expect.poll(() => changeSince(page, after)).toBeLessThan(0.0005);

    await stage(page).focus();
    await page.keyboard.press("ArrowLeft");
    await expect.poll(() => changeSince(page, after)).toBeGreaterThan(0.002);
    await page.getByRole("button", { name: "Reset camera" }).click();
    await expect.poll(() => changeSince(page, after)).toBeLessThan(0.0005);
  });
}

test("dragging and the wheel move the camera", async ({ page }) => {
  await page.goto("physics/?scene=die");
  await expect(page.locator("[data-renderer]")).toHaveText("Drawn by WebGPU");
  const start = await shoot(page);
  await stage(page).hover();
  await page.mouse.down();
  await page.mouse.move(200, 500, { steps: 3 });
  await page.mouse.up();
  const dragged = await shoot(page);
  expect(await difference(page, start, dragged)).toBeGreaterThan(0.002);
  await stage(page).hover();
  await page.mouse.wheel(0, -200);
  await expect.poll(() => changeSince(page, dragged)).toBeGreaterThan(0.002);
  await page.getByRole("button", { name: "Reset camera" }).click();
  await expect.poll(() => changeSince(page, start)).toBeLessThan(0.0005);
});

test("back and forward move by the chosen number of steps", async ({ page }) => {
  await page.goto("physics/?scene=materials");
  const playback = page.getByRole("region", { name: "Playback" });
  await playback.getByLabel("Back and forward by").selectOption("60 steps");
  await playback.getByRole("button", { name: "Forward" }).click();
  await playback.getByRole("button", { name: "Forward" }).click();
  await expect(playback).toContainText("120 of 600, 2.00 s");
  await playback.getByRole("button", { name: "Back" }).click();
  await expect(page).toHaveURL(/step=60$/);
});

test("with reduced motion, running jumps to the end", async ({ page }) => {
  await page.emulateMedia({ reducedMotion: "reduce" });
  await page.goto("physics/?scene=tower");
  const playback = page.getByRole("region", { name: "Playback" });
  await playback.getByRole("button", { name: "Run" }).click();
  await expect(playback).toContainText("480 of 480");
});

test("links to the sections of the former page open their scenes", async ({ page }) => {
  await page.goto("physics/#tower-impact");
  await expect(page).toHaveURL(/\/physics\/\?scene=tower$/);
  await expect(page.getByRole("heading", { level: 1 })).toHaveText("A heavy ball hits a tower");
});

test("every scene is drawn without WebGPU", async ({ page }) => {
  await page.addInitScript(() =>
    Object.defineProperty(Navigator.prototype, "gpu", { get: () => undefined }),
  );
  for (const scene of ["room", "tower", "die"]) {
    await page.goto(`physics/?scene=${scene}&step=100`);
    await expect(page.locator("[data-renderer]")).toHaveText("Drawn by Canvas 2D");
    expect(await drawn(page)).toBeGreaterThan(0.005);
  }
  await page.goto("?webgpu=1");
  await expect(page.getByText("This browser has no WebGPU.")).toBeVisible();
});

test("the counts are the same in this browser as in the repository", async ({ page }) => {
  await page.goto("benchmarks/");
  await page.getByRole("button", { name: "Count again on this device" }).click();
  await expect(page.getByRole("status")).toHaveText("All 540 counts are the same on this device");
});

test("the charts show the numbers of the table", async ({ page }) => {
  await page.goto("benchmarks/?workload=churn-128");
  // The page arrives with the usual workload and reads the address when its code has started.
  await expect(page.getByLabel("Workload", { exact: true })).toHaveValue("churn-128");
  const [header, ...rows] = await page
    .getByRole("table", { name: "All counts" })
    .getByRole("row")
    .evaluateAll((all) => all.map((row) => [...row.children].map((cell) => cell.textContent)));
  expect(rows).toHaveLength(36);
  const shown = rows.filter(
    ([workload]) => workload === "128 entities that lose and regain components",
  );
  for (const [chart, counter] of [
    ["Lookups of a second component", "component lookups"],
    ["Moves into another table", "structural table transitions"],
    ["Updates of the stored query", "query cache updates"],
  ] as const) {
    const values = await page
      .getByRole("list", { name: chart })
      .getByRole("listitem")
      .evaluateAll((items) => items.map((item) => item.children[1]!.textContent));
    expect(values).toEqual(shown.map((cells) => cells[header!.indexOf(counter)]));
  }
});

test("an own workload is counted while the sliders move", async ({ page }) => {
  await page.goto("benchmarks/?workload=own");
  const visited = page.getByRole("region", { name: "Entities visited to move them" });
  // 500 entities, 8 rounds, every second one moves.
  await expect(visited.getByRole("listitem").first()).toHaveText("Ordered map4,000");
  await expect(visited.getByRole("listitem").last()).toHaveText("Archetype table2,000");
  const entities = page.getByRole("slider", { name: "Entities", exact: true });
  await entities.focus();
  await page.keyboard.press("End");
  await expect(visited.getByRole("listitem").first()).toHaveText("Ordered map16,000");
  await page.getByLabel("Kind").selectOption("Components come and go");
  await expect(
    page.getByRole("region", { name: "Moves into another table" }).getByRole("listitem").last(),
  ).toHaveText("Archetype table20,000");
});

test("a missing module is reported instead of an empty page", async ({ page }) => {
  await page.route("**/ecs_web_demo.wasm", (route) => route.fulfill({ status: 404 }));
  await page.goto("physics/");
  await expect(page.getByRole("status")).toHaveText("The WebAssembly module did not load (404).");
  await page.unroute("**/ecs_web_demo.wasm");
  await page.getByRole("button", { name: "Try again" }).click();
  await expect(page.locator("[data-renderer]")).toHaveText("Drawn by WebGPU");
  // The browser itself logs the failed download.
  problems.set(page, []);
});

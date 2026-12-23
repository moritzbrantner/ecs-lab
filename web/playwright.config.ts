import { defineConfig, devices } from "@playwright/test";

const port = process.env.PORT ?? "4405";
const url = `http://localhost:${port}/ecs-lab/`;

export default defineConfig({
  testDir: "test/browser",
  // Rendering in software is slow on busy machines.
  timeout: 90_000,
  expect: { timeout: 20_000 },
  workers: 2,
  forbidOnly: Boolean(process.env.CI),
  use: {
    baseURL: url,
    // Software WebGPU, so the shaders really run on machines without a GPU.
    launchOptions: {
      args: [
        "--enable-unsafe-webgpu",
        "--use-webgpu-adapter=swiftshader",
        "--enable-features=Vulkan",
        "--use-vulkan=swiftshader",
        "--disable-vulkan-surface",
        "--use-angle=swiftshader",
      ],
    },
  },
  projects: [
    { name: "desktop", use: { ...devices["Desktop Chrome"] } },
    { name: "phone", use: { ...devices["Pixel 7"] } },
  ],
  webServer: {
    command: "bun run preview",
    env: { PORT: port },
    url,
    reuseExistingServer: false,
  },
});

// usage: node snap.mjs <distRootBase> <port> <outPrefix> path...
import { createRequire } from "module";
const { chromium } = createRequire(process.cwd() + "/")("@playwright/test");
const [base, out, ...paths] = process.argv.slice(2);
const b = await chromium.launch({
  args: [
    "--enable-unsafe-webgpu",
    "--use-webgpu-adapter=swiftshader",
    "--enable-features=Vulkan",
    "--use-vulkan=swiftshader",
    "--disable-vulkan-surface",
    "--use-angle=swiftshader",
  ],
});
await Promise.all(
  paths.flatMap((p) =>
    [
      ["d", 1280, 900, "dark"],
      ["l", 1280, 900, "light"],
      ["m", 390, 844, "dark"],
    ].map(async ([n, w, h, c]) => {
      const x = await b.newContext({ viewport: { width: w, height: h }, colorScheme: c });
      const g = await x.newPage();
      g.on(
        "console",
        (m) => ["error", "warning"].includes(m.type()) && console.log(p, n, m.text().slice(0, 300)),
      );
      g.on("pageerror", (e) => console.log(p, n, e.message.slice(0, 300)));
      await g.goto(base + p, { waitUntil: "networkidle" });
      await g.waitForTimeout(3000);
      await g.screenshot({
        path: `${out}-${p.replace(/\W/g, "") || "home"}-${n}.png`,
        fullPage: n !== "l",
      });
    }),
  ),
);
await b.close();

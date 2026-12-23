import path from "node:path";
import type { NextConfig } from "next";

const nextConfig: NextConfig = {
  output: "export",
  trailingSlash: true,
  basePath: "/ecs-lab",
  // Both are used from source, which needs no build when they are installed.
  transpilePackages: ["@moritzbrantner/charts", "@moritzbrantner/tables"],
  images: { unoptimized: true },
  // The committed results live outside this directory.
  turbopack: { root: path.join(import.meta.dirname, "..") },
};

export default nextConfig;

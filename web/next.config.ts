import path from "node:path";
import type { NextConfig } from "next";

const nextConfig: NextConfig = {
  output: "export",
  trailingSlash: true,
  basePath: "/ecs-lab",
  images: { unoptimized: true },
  // The committed results live outside this directory.
  turbopack: { root: path.join(import.meta.dirname, "..") },
};

export default nextConfig;

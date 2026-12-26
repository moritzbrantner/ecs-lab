import type { Metadata } from "next";

import { World } from "../components/world";

export const metadata: Metadata = {
  // The home page does not get the title template of the layout beside it.
  title: { absolute: "World · ECS Lab" },
  description: "Edit the components of entities and watch the Rust physics move them.",
};

export default function Page() {
  return <World />;
}

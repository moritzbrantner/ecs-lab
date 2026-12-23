import type { Metadata } from "next";

import { World } from "../components/world";

export const metadata: Metadata = {
  description: "Edit the components of entities and watch the Rust physics move them.",
};

export default function Page() {
  return <World />;
}

import type { Metadata } from "next";

import { Physics } from "../../components/physics";

export const metadata: Metadata = {
  title: "Physics",
  description:
    "Rapier simulations stored as components: a full room, a tower, a die and materials.",
};

export default function Page() {
  return <Physics />;
}

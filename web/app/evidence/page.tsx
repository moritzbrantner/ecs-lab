import { readFileSync } from "node:fs";
import { join } from "node:path";
import type { Metadata } from "next";

import { Storage } from "../../components/storage";
import { parseCommitted } from "../../lib/storage";

export const metadata: Metadata = {
  title: "Storage",
  description: "How much work four ways to store components need for the same workload.",
};

export default function Page() {
  const file = join(process.cwd(), "../.performance/storage-ratchet.tsv");
  return <Storage committed={parseCommitted(readFileSync(file, "utf8"))} />;
}

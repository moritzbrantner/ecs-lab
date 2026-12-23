import { readFileSync } from "node:fs";
import { join } from "node:path";
import type { Metadata } from "next";

import { Benchmarks } from "../../components/benchmarks";
import { parseCommitted } from "../../lib/benchmarks";

export const metadata: Metadata = {
  title: "Benchmarks",
  description: "How much work four ways to store components need for the same workload.",
};

export default function Page() {
  const file = join(process.cwd(), "../.performance/storage-ratchet.tsv");
  return <Benchmarks committed={parseCommitted(readFileSync(file, "utf8"))} />;
}

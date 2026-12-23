"use client";

import { PageShell, ShowcaseShell, labCatalog } from "@moritzbrantner/ui/shell";
import Link from "next/link";
import { usePathname } from "next/navigation";
import type { ReactNode } from "react";

const pages = [
  { label: "World", href: "/" },
  { label: "Physics", href: "/physics/" },
  { label: "Benchmarks", href: "/benchmarks/" },
];

export function SiteFrame({ children }: { children: ReactNode }) {
  const pathname = usePathname();
  return (
    <ShowcaseShell
      projects={labCatalog}
      currentId="ecs-lab"
      homeHref="/"
      linkComponent={Link}
      familyLabel="Labs"
      nav={pages.map(({ label, href }) => ({
        label,
        href,
        active: pathname === href,
      }))}
      builtWith={[
        {
          label: "ui",
          href: "https://github.com/moritzbrantner/ui",
          description: "Components, theme and this page frame.",
        },
        {
          label: "charts",
          href: "https://github.com/moritzbrantner/charts",
          description: "The charts of the benchmarks.",
        },
        {
          label: "tables",
          href: "https://github.com/moritzbrantner/tables",
          description: "The table of all counts.",
        },
        {
          label: "rust-kernels",
          href: "https://github.com/moritzbrantner/rust-kernels",
          description: "Finds which bodies overlap in the world on the first page.",
        },
        {
          label: "Performance Evidence",
          href: "https://github.com/moritzbrantner/performance-evidence",
          description: "Defines the format every counted result is checked against.",
        },
        {
          label: "Moonlight",
          href: "https://github.com/moritzbrantner/moonlight",
          description: "Compares the behavior of a change with the version before it.",
        },
      ]}
    >
      <PageShell background="none" maxWidth="wide">
        {children}
      </PageShell>
    </ShowcaseShell>
  );
}

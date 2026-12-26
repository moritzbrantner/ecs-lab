"use client";

import { Button } from "@moritzbrantner/ui/components/stable/button";

/** Says that the Rust module is on its way, or why it did not come. */
export function Loading({ problem, retry }: { problem?: string | undefined; retry(): void }) {
  return (
    <div className="flex flex-wrap items-center gap-3 text-sm">
      <p role="status">{problem ?? "Loading the physics"}</p>
      {problem ? (
        <Button variant="outline" onClick={retry}>
          Try again
        </Button>
      ) : null}
    </div>
  );
}

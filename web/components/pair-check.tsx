"use client";

import { Checkbox } from "@moritzbrantner/ui/components/stable/checkbox";
import { useEffect, useState } from "react";

import { messageOf } from "../lib/format";
import { type Bounds, findPairsOnGpu } from "../lib/pairs";

/** Finds the overlaps again in a compute shader and compares every bit with the answer from Rust. */
export function PairCheck(props: {
  on: boolean;
  change(on: boolean): void;
  bounds: Bounds[];
  words: Uint32Array;
  /** Nothing is checked while the bodies move. */
  moving: boolean;
}) {
  const { on, change, bounds, words, moving } = props;
  const [result, setResult] = useState<{ words: Uint32Array; text: string }>();

  useEffect(() => {
    if (!on || moving) return;
    let left = false;
    findPairsOnGpu(bounds)
      .then(({ words: found, milliseconds }) =>
        found.length === words.length && found.every((word, index) => word === words[index])
          ? `The GPU finds the same pairs, in ${milliseconds.toFixed(1)} ms`
          : "The GPU finds other pairs than Rust",
      )
      .catch(messageOf)
      .then((text) => !left && setResult({ words, text }));
    return () => {
      left = true;
    };
  }, [on, moving, bounds, words]);

  return (
    <div className="grid gap-1 text-sm">
      <label className="flex min-h-10 items-center gap-2">
        <Checkbox checked={on} onCheckedChange={(checked) => change(checked === true)} />
        Check pairs on the GPU
      </label>
      {on ? (
        <p role="status" className="text-muted-foreground">
          {result?.words === words ? result.text : "Checking when the bodies stop"}
        </p>
      ) : null}
    </div>
  );
}

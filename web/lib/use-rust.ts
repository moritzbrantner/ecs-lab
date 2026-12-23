"use client";

import { useEffect, useState } from "react";

import { messageOf } from "./format";
import { type Rust, loadRust } from "./rust";

/** The loaded module, or why it could not be loaded. */
export function useRust(): { rust?: Rust; problem?: string } {
  const [state, setState] = useState<{ rust?: Rust; problem?: string }>({});
  useEffect(() => {
    let left = false;
    loadRust().then(
      (rust) => !left && setState({ rust }),
      (cause) => !left && setState({ problem: messageOf(cause) }),
    );
    return () => {
      left = true;
    };
  }, []);
  return state;
}

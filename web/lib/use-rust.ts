"use client";

import { useEffect, useState } from "react";

import { messageOf } from "./format";
import { type Rust, loadRust } from "./rust";

/** The loaded module, or why it could not be loaded and a way to try again. */
export function useRust(): { rust?: Rust; problem?: string; retry(): void } {
  const [state, setState] = useState<{ rust?: Rust; problem?: string }>({});
  const [attempt, setAttempt] = useState(0);
  useEffect(() => {
    let left = false;
    loadRust().then(
      (rust) => !left && setState({ rust }),
      (cause) => !left && setState({ problem: messageOf(cause) }),
    );
    return () => {
      left = true;
    };
  }, [attempt]);
  return {
    ...state,
    retry() {
      setState({});
      setAttempt((current) => current + 1);
    },
  };
}

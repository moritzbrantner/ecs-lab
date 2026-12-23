"use client";

import { useEffect, useEffectEvent, useState } from "react";

/** Rust records 60 steps for every second. */
export const stepsPerSecond = 60;

/**
 * Plays a recorded simulation. The address holds the step while nothing moves (`settled`), and
 * `settle` writes it there.
 */
export function usePlayback(steps: number, settled: number, settle: (step: number) => void) {
  const [moving, setMoving] = useState<{ step: number; playing: boolean }>();
  const [address, setAddress] = useState(settled);
  if (address !== settled) {
    // The new step arrived in the address, by us or by going back.
    setAddress(settled);
    setMoving(undefined);
  }
  const step = moving?.step ?? settled;
  const playing = moving?.playing ?? false;

  const stopAt = (next: number) => {
    const at = Math.max(0, Math.min(steps, next));
    setMoving(at === settled ? undefined : { step: at, playing: false });
    settle(at);
  };
  const advance = useEffectEvent((next: number) => {
    if (next >= steps) stopAt(steps);
    else setMoving({ step: next, playing: true });
  });
  const pause = useEffectEvent(() => stopAt(step));

  useEffect(() => {
    if (!playing) return;
    const from = step;
    let started: number | undefined;
    let request = requestAnimationFrame(function tick(now) {
      started ??= now;
      request = requestAnimationFrame(tick);
      advance(from + Math.floor(((now - started) / 1000) * stepsPerSecond));
    });
    const hide = () => document.hidden && pause();
    document.addEventListener("visibilitychange", hide);
    return () => {
      cancelAnimationFrame(request);
      document.removeEventListener("visibilitychange", hide);
    };
    // `step` is only where this run begins.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [playing]);

  return {
    step,
    playing,
    stopAt,
    /** Shows a step without keeping it, while the slider is held. */
    preview: (next: number) => setMoving({ step: next, playing: false }),
    play() {
      if (matchMedia("(prefers-reduced-motion: reduce)").matches) stopAt(steps);
      else setMoving({ step: step >= steps ? 0 : step, playing: true });
    },
  };
}

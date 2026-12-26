"use client";

import { NumericInput } from "@moritzbrantner/ui/components/stable/numeric-input";
import { Slider } from "@moritzbrantner/ui/components/stable/slider";
import { type FormEvent, useId, useState } from "react";

import { formatCount } from "../lib/format";

/**
 * A number to type or to drag. `value`, `min`, `max` and `step` are whole numbers. The visitor
 * sees them divided by `scale`.
 */
export function NumberField(props: {
  /** The full name, also for screen readers. */
  name: string;
  /** A shorter text to show where the heading above already says the rest. */
  label?: string;
  value: number;
  min: number;
  max: number;
  step?: number;
  scale?: number;
  disabled?: boolean;
  change(value: number): void;
  focus?(): void;
}) {
  const { name, label = name, value, min, max, step = 1, scale = 1, disabled = false } = props;
  const [problem, setProblem] = useState<string>();
  const note = useId();
  const shown = (whole: number) => formatCount(whole / scale);
  const range = `${shown(min)} to ${shown(max)}`;

  function check(event: FormEvent<HTMLInputElement>) {
    const typed = event.currentTarget.value.trim();
    // An empty field or a lone sign is only a number that is not finished.
    if (/^[+-]?\.?$/.test(typed)) return setProblem(undefined);
    const whole = Number(typed) * scale;
    if (Number.isNaN(whole)) setProblem("Not a number");
    else if (whole < min || whole > max) setProblem(`Only ${range}`);
    else if (scale === 1 && !Number.isInteger(whole)) setProblem("Whole numbers only");
    else setProblem(undefined);
  }

  function commit(whole: number) {
    const next = Math.min(max, Math.max(min, Math.round(whole)));
    if (next !== value) props.change(next);
  }

  return (
    <div className="grid min-w-0 content-start gap-1 text-sm" onFocus={props.focus}>
      <div className="flex flex-wrap items-baseline justify-between gap-x-2">
        <label htmlFor={`${note}-input`}>{label}</label>
        <span id={note} className="text-xs text-muted-foreground tabular-nums">
          {range}
        </span>
      </div>
      <NumericInput
        id={`${note}-input`}
        aria-label={name}
        aria-describedby={note}
        aria-invalid={problem !== undefined}
        className="min-h-10"
        value={value / scale}
        min={min / scale}
        max={max / scale}
        step={step / scale}
        smallStep={1 / scale}
        disabled={disabled}
        onInput={check}
        // Both take the nearest allowed value or the last good one.
        onBlur={() => setProblem(undefined)}
        onKeyDown={(event) => {
          if (event.key === "Enter" || event.key === "Escape") setProblem(undefined);
          if (event.key.startsWith("Arrow")) setProblem(undefined);
        }}
        onValueChange={(next) => commit(next * scale)}
      />
      {problem ? (
        <p role="alert" className="text-xs text-destructive">
          {problem}
        </p>
      ) : null}
      <Slider
        thumbAriaLabel={name}
        value={[value]}
        min={min}
        max={max}
        step={step}
        disabled={disabled}
        onValueChange={([next]) => {
          setProblem(undefined);
          commit(next!);
        }}
      />
    </div>
  );
}

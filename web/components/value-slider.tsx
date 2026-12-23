import { Slider } from "@moritzbrantner/ui/components/stable/slider";

export function ValueSlider(props: {
  label: string;
  value: number;
  shown?: string;
  min: number;
  max: number;
  step?: number;
  disabled?: boolean;
  change(value: number): void;
  /** Called once when the slider is let go. */
  commit?(value: number): void;
}) {
  const { label, value, shown = String(value), min, max, step = 1, disabled, change } = props;
  return (
    <div className="grid gap-2 text-sm">
      <div className="flex justify-between gap-2">
        <span>{label}</span>
        <span className="tabular-nums">{shown}</span>
      </div>
      <Slider
        thumbAriaLabel={label}
        value={[value]}
        min={min}
        max={max}
        step={step}
        disabled={disabled ?? false}
        onValueChange={([next]) => change(next!)}
        onValueCommit={([next]) => props.commit?.(next!)}
      />
    </div>
  );
}

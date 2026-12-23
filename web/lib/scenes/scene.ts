import type { Camera } from "../camera";
import type { GpuTarget, Wire } from "../draw";
import type { Rust } from "../rust";

/** A recorded Rust simulation that is shown in space. */
export type Scene<Frame> = {
  camera: Camera;
  /** What Rust reports for one step. */
  read(rust: Rust, step: number): Frame;
  wires(frame: Frame): Wire[];
  /** Fails if this browser cannot use the GPU. */
  onGpu(canvas: HTMLCanvasElement): Promise<GpuTarget<Frame>>;
  gpuName: string;
  facts(frame: Frame): [label: string, value: string][];
};

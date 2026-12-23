import type { Vec3 } from "../camera";
import { type Wire, centerOf } from "../draw";
import { base } from "../repository";
import type { Scene } from "./scene";

type TowerFrame = { wires: Wire[]; spinning: number; touching: number };

/** The parts of `experiments/tower-wgpu-renderer` that wasm-bindgen exports. */
type TowerRenderer = {
  default(): Promise<unknown>;
  create_tower_renderer(canvas: HTMLCanvasElement): Promise<{
    render(
      corners: Float32Array,
      width: number,
      height: number,
      yaw: number,
      pitch: number,
      radius: number,
      targetX: number,
      targetY: number,
      targetZ: number,
      dark: boolean,
    ): void;
    free(): void;
  }>;
};

const [floor, ball] = [0, 1];

export const tower: Scene<TowerFrame> = {
  camera: { yaw: 38, pitch: 22, radius: 49, target: [-3, 7, 0] },
  gpuName: "Rust and wgpu",
  read(rust, step) {
    const wires = Array.from({ length: rust.physics_tower_demo_body_count() }, (_, body) => {
      const role = rust.physics_tower_demo_body_role(body);
      const corners = Array.from({ length: 8 }, (__, corner): Vec3 => [
        rust.physics_tower_demo_vertex_x(body, corner, step),
        rust.physics_tower_demo_vertex_y(body, corner, step),
        rust.physics_tower_demo_vertex_z(body, corner, step),
      ]);
      return { corners, fixed: role === floor, ball: role === ball };
    });
    return {
      wires,
      spinning: rust.physics_tower_demo_spinning_bodies(step),
      touching: rust.physics_tower_demo_contact_pairs(step),
    };
  },
  wires: ({ wires }) => wires,
  async onGpu(canvas) {
    if (!navigator.gpu) throw new Error("This browser has no WebGPU.");
    // Built by scripts/build-wasm.sh next to the site, so the bundler must leave the address alone.
    const url = `${base}/pkg/tower_wgpu_renderer.js`;
    const renderer = (await import(/* turbopackIgnore: true */ url)) as TowerRenderer;
    await renderer.default();
    const target = await renderer.create_tower_renderer(canvas);
    return {
      draw({ wires }, { yaw, pitch, radius, target: at }, dark) {
        const corners = new Float32Array(wires.flatMap((wire) => wire.corners.flat()));
        const { width, height } = canvas;
        target.render(corners, width, height, yaw, pitch, radius, ...at, dark);
      },
      free: () => target.free(),
    };
  },
  facts({ wires, spinning, touching }) {
    const [x, y] = centerOf(wires.find((wire) => wire.ball)!.corners);
    return [
      ["Ball", `${x.toFixed(1)} across, ${y.toFixed(1)} high`],
      ["Spinning bodies", String(spinning)],
      ["Touching pairs", String(touching)],
    ];
  },
};

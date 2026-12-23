import { type Box, cornersOf, edges } from "./boxes";
import { type Camera, type Vec3, project, viewProjection } from "./camera";
import { base } from "./repository";

/** Draws one state of a scene. The canvas already has the right size. */
export type Draw<Frame> = (frame: Frame, camera: Camera, dark: boolean) => void;

/** A canvas that belongs to the GPU until it is freed. */
export type GpuTarget<Frame> = { draw: Draw<Frame>; free(): void };

/** What is left of a body when only its edges are drawn. */
export type Wire = { corners: Vec3[]; fixed: boolean; ball?: boolean; label?: string };

export const wireOf = (box: Box): Wire => ({
  corners: cornersOf(box),
  fixed: box.fixed,
  ...(box.label && { label: box.label }),
});

/** Canvas 2D, for browsers without WebGPU. */
export function drawWires(canvas: HTMLCanvasElement): Draw<Wire[]> {
  const context = canvas.getContext("2d");
  if (!context) throw new Error("This browser cannot draw the scene.");
  return (wires, camera, dark) => {
    const { width, height } = canvas;
    const scale = width / Math.max(1, canvas.clientWidth);
    const matrix = viewProjection(camera, width / height);
    const ink = dark ? "240,240,240" : "20,20,20";
    context.fillStyle = dark ? "#0b0c0f" : "#f5f5f2";
    context.fillRect(0, 0, width, height);
    context.font = `600 ${12 * scale}px system-ui, sans-serif`;
    for (const { corners, fixed, ball, label } of wires) {
      const points = corners.map((corner) => project(corner, matrix, width, height));
      const middle = project(centerOf(corners), matrix, width, height);
      if (ball && middle) {
        // The corners belong to a cube around the ball.
        const reach = facesOf(corners).map((face) => {
          const [x, y] = project(face, matrix, width, height) ?? middle;
          return Math.hypot(x - middle[0], y - middle[1]);
        });
        context.beginPath();
        context.arc(...middle, Math.max(...reach), 0, 7);
        context.fillStyle = dark ? "#c98320" : "#9b5b09";
        context.fill();
        continue;
      }
      context.beginPath();
      for (const [from, to] of edges) {
        const [start, end] = [points[from], points[to]];
        if (!start || !end) continue;
        context.moveTo(...start);
        context.lineTo(...end);
      }
      context.lineWidth = (fixed ? 1 : 1.6) * scale;
      context.strokeStyle = `rgba(${ink},${fixed ? 0.3 : 0.85})`;
      context.stroke();
      if (label && middle) {
        context.fillStyle = `rgb(${ink})`;
        context.fillText(label, middle[0] + 5 * scale, middle[1] - 5 * scale);
      }
    }
  };
}

/** Middle of all corners. */
export const centerOf = (points: Vec3[]) =>
  [0, 1, 2].map(
    (axis) => points.reduce((sum, point) => sum + point[axis]!, 0) / points.length,
  ) as Vec3;

/** Middles of three faces, where the ball inside the cube touches them. */
const facesOf = (corners: Vec3[]) =>
  [1, 2, 4].map((bit) => centerOf(corners.filter((_, corner) => corner & bit)));

/** WebGPU with `shaders/boxes.wgsl`. One instance per box. */
export async function drawBoxes(
  canvas: HTMLCanvasElement,
  most: number,
): Promise<GpuTarget<Box[]>> {
  const adapter = await navigator.gpu?.requestAdapter({ powerPreference: "high-performance" });
  if (!adapter) throw new Error("This browser has no WebGPU.");
  const response = await fetch(`${base}/shaders/boxes.wgsl`);
  if (!response.ok) throw new Error(`The shader did not load (${response.status}).`);
  const code = await response.text();
  const device = await adapter.requestDevice();
  const format = navigator.gpu.getPreferredCanvasFormat();
  const module = device.createShaderModule({ code });
  const pipeline = await device.createRenderPipelineAsync({
    layout: "auto",
    vertex: {
      module,
      entryPoint: "vs_main",
      buffers: [
        {
          arrayStride: 24,
          attributes: [
            { shaderLocation: 0, offset: 0, format: "float32x3" },
            { shaderLocation: 1, offset: 12, format: "float32x3" },
          ],
        },
      ],
    },
    fragment: { module, entryPoint: "fs_main", targets: [{ format }] },
    primitive: { topology: "triangle-list", cullMode: "back" },
    depthStencil: { format: "depth24plus", depthWriteEnabled: true, depthCompare: "less" },
  });
  const context = canvas.getContext("webgpu");
  if (!context) throw new Error("This browser cannot show WebGPU.");
  context.configure({ device, format, alphaMode: "opaque" });

  const cube = cubeTriangles();
  const vertices = device.createBuffer({
    size: cube.byteLength,
    usage: GPUBufferUsage.VERTEX | GPUBufferUsage.COPY_DST,
  });
  device.queue.writeBuffer(vertices, 0, cube);
  const matrix = device.createBuffer({
    size: 64,
    usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST,
  });
  const instances = device.createBuffer({
    size: most * 64,
    usage: GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_DST,
  });
  const group = device.createBindGroup({
    layout: pipeline.getBindGroupLayout(0),
    entries: [
      { binding: 0, resource: { buffer: matrix } },
      { binding: 1, resource: { buffer: instances } },
    ],
  });
  let depth: GPUTexture | undefined;

  const draw: Draw<Box[]> = (boxes, camera, dark) => {
    const { width, height } = canvas;
    if (depth?.width !== width || depth.height !== height) {
      depth?.destroy();
      depth = device.createTexture({
        size: [width, height],
        format: "depth24plus",
        usage: GPUTextureUsage.RENDER_ATTACHMENT,
      });
    }
    device.queue.writeBuffer(matrix, 0, viewProjection(camera, width / height));
    const packed = boxes.flatMap(({ center, half, orientation, color }) => [
      ...center,
      0,
      ...half,
      0,
      ...orientation,
      ...color,
      1,
    ]);
    device.queue.writeBuffer(instances, 0, new Float32Array(packed));
    const encoder = device.createCommandEncoder();
    const pass = encoder.beginRenderPass({
      colorAttachments: [
        {
          view: context.getCurrentTexture().createView(),
          clearValue: dark ? [0.035, 0.04, 0.05, 1] : [0.96, 0.96, 0.95, 1],
          loadOp: "clear",
          storeOp: "store",
        },
      ],
      depthStencilAttachment: {
        view: depth.createView(),
        depthClearValue: 1,
        depthLoadOp: "clear",
        depthStoreOp: "discard",
      },
    });
    pass.setPipeline(pipeline);
    pass.setBindGroup(0, group);
    pass.setVertexBuffer(0, vertices);
    pass.draw(36, boxes.length);
    pass.end();
    device.queue.submit([encoder.finish()]);
  };
  return { draw, free: () => device.destroy() };
}

/** Position and normal of the 36 triangle corners of a cube from -1 to 1. */
function cubeTriangles() {
  const data: number[] = [];
  for (const axis of [0, 1, 2]) {
    for (const side of [1, -1]) {
      // Seen from outside, the corners go counterclockwise.
      for (const [u, v] of [
        [-1, -1],
        [1, -1],
        [1, 1],
        [-1, -1],
        [1, 1],
        [-1, 1],
      ] as const) {
        const position = [0, 0, 0];
        const normal = [0, 0, 0];
        position[axis] = side;
        position[(axis + 1) % 3] = u * side;
        position[(axis + 2) % 3] = v;
        normal[axis] = side;
        data.push(...position, ...normal);
      }
    }
  }
  return new Float32Array(data);
}

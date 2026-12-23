import { base } from "./repository";

/**
 * Rust and the compute shader both answer "which bodies overlap" with one bit per pair, in the
 * order (0,1), (0,2), … (1,2), ….
 */
export function overlappingPairs(words: Uint32Array, count: number): [number, number][] {
  const pairs: [number, number][] = [];
  let index = 0;
  for (let left = 0; left < count; left += 1) {
    for (let right = left + 1; right < count; right += 1, index += 1) {
      if (words[index >>> 5]! & (1 << (index & 31))) pairs.push([left, right]);
    }
  }
  return pairs;
}

/** Smallest and largest corner of a body. */
export type Bounds = { min: number[]; max: number[] };

/** Runs `shaders/pairs.wgsl` and returns its bits and the time from upload to answer. */
export async function findPairsOnGpu(
  bounds: Bounds[],
): Promise<{ words: Uint32Array; milliseconds: number }> {
  const adapter = await navigator.gpu?.requestAdapter({ powerPreference: "high-performance" });
  if (!adapter) throw new Error("This browser has no WebGPU.");
  const response = await fetch(`${base}/shaders/pairs.wgsl`);
  if (!response.ok) throw new Error(`The shader did not load (${response.status}).`);
  const code = await response.text();

  const device = await adapter.requestDevice();
  try {
    const pipeline = await device.createComputePipelineAsync({
      layout: "auto",
      compute: { module: device.createShaderModule({ code }), entryPoint: "main" },
    });
    const wordCount = Math.ceil((bounds.length * (bounds.length - 1)) / 2 / 32);
    const bytes = Math.max(4, wordCount * 4);
    const buffer = (size: number, usage: number) => device.createBuffer({ size, usage });
    const input = buffer(
      Math.max(32, bounds.length * 32),
      GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_DST,
    );
    const output = buffer(bytes, GPUBufferUsage.STORAGE | GPUBufferUsage.COPY_SRC);
    const answer = buffer(bytes, GPUBufferUsage.COPY_DST | GPUBufferUsage.MAP_READ);
    const params = buffer(16, GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST);
    const group = device.createBindGroup({
      layout: pipeline.getBindGroupLayout(0),
      entries: [input, output, params].map((entry, binding) => ({
        binding,
        resource: { buffer: entry },
      })),
    });

    const started = performance.now();
    const corners = bounds.flatMap(({ min, max }) => [...min, 0, ...max, 0]);
    device.queue.writeBuffer(input, 0, new Float32Array(corners));
    device.queue.writeBuffer(params, 0, new Uint32Array([bounds.length, wordCount, 0, 0]));
    const encoder = device.createCommandEncoder();
    const pass = encoder.beginComputePass();
    pass.setPipeline(pipeline);
    pass.setBindGroup(0, group);
    const groups = Math.ceil(bounds.length / 8);
    pass.dispatchWorkgroups(groups, groups);
    pass.end();
    encoder.copyBufferToBuffer(output, 0, answer, 0, bytes);
    device.queue.submit([encoder.finish()]);
    await answer.mapAsync(GPUMapMode.READ);
    const words = new Uint32Array(answer.getMappedRange().slice(0, wordCount * 4));
    return { words, milliseconds: performance.now() - started };
  } finally {
    device.destroy();
  }
}

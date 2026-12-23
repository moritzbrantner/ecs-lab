export type Vec3 = [number, number, number];

/** Looks at `target` from `radius` away. The angles are in degrees. */
export type Camera = { yaw: number; pitch: number; radius: number; target: Vec3 };

const clamp = (value: number, min: number, max: number) => Math.max(min, Math.min(max, value));
const radians = (degrees: number) => (degrees * Math.PI) / 180;

export const orbit = (camera: Camera, dx: number, dy: number): Camera => ({
  ...camera,
  yaw: camera.yaw + dx,
  pitch: clamp(camera.pitch + dy, -70, 78),
});

export const zoom = (camera: Camera, factor: number): Camera => ({
  ...camera,
  radius: clamp(camera.radius * factor, 12, 110),
});

/** Moves the target with the pointer, given in pixels. */
export function pan(camera: Camera, dx: number, dy: number): Camera {
  const { right, up } = axes(camera);
  const scale = camera.radius * 0.002;
  const moved = camera.target.map(
    (value, axis) => value + (dy * up[axis]! - dx * right[axis]!) * scale,
  );
  return {
    ...camera,
    target: [clamp(moved[0]!, -35, 35), clamp(moved[1]!, -10, 30), clamp(moved[2]!, -35, 35)],
  };
}

/** The camera after a key press, or nothing if the key does not move it. */
export function steer(camera: Camera, key: string): Camera | undefined {
  switch (key) {
    case "ArrowLeft":
      return orbit(camera, -4, 0);
    case "ArrowRight":
      return orbit(camera, 4, 0);
    case "ArrowUp":
      return orbit(camera, 0, 3);
    case "ArrowDown":
      return orbit(camera, 0, -3);
    case "+":
    case "=":
      return zoom(camera, 0.9);
    case "-":
    case "_":
      return zoom(camera, 1 / 0.9);
    default:
      return undefined;
  }
}

/** Directions of the picture in the world. `back` points from the target to the eye. */
function axes({ yaw, pitch }: Camera): { right: Vec3; up: Vec3; back: Vec3 } {
  const [sinYaw, cosYaw] = [Math.sin(radians(yaw)), Math.cos(radians(yaw))];
  const [sinPitch, cosPitch] = [Math.sin(radians(pitch)), Math.cos(radians(pitch))];
  return {
    right: [cosYaw, 0, -sinYaw],
    up: [-sinYaw * sinPitch, cosPitch, -cosYaw * sinPitch],
    back: [cosPitch * sinYaw, sinPitch, cosPitch * cosYaw],
  };
}

const near = 0.1;
const far = 180;
const focus = 1 / Math.tan(radians(46) / 2);

/** Column by column, for clip depths from 0 to 1. */
export function viewProjection(camera: Camera, aspect: number): Float32Array<ArrayBuffer> {
  const { right, up, back } = axes(camera);
  const depth = far / (near - far);
  const dot = (axis: Vec3) => axis.reduce((sum, value, at) => sum + value * camera.target[at]!, 0);
  const column = (at: number) => [
    (focus / aspect) * right[at]!,
    focus * up[at]!,
    depth * back[at]!,
    -back[at]!,
  ];
  const distance = dot(back) + camera.radius;
  return new Float32Array([
    ...column(0),
    ...column(1),
    ...column(2),
    (-focus / aspect) * dot(right),
    -focus * dot(up),
    -depth * distance + near * depth,
    distance,
  ]);
}

/** Where a point lands in a picture of this size, or nothing if it is behind the eye. */
export function project(
  [x, y, z]: Vec3,
  matrix: Float32Array,
  width: number,
  height: number,
): [number, number] | undefined {
  const row = (at: number) =>
    matrix[at]! * x + matrix[at + 4]! * y + matrix[at + 8]! * z + matrix[at + 12]!;
  const w = row(3);
  if (w <= near) return undefined;
  return [(row(0) / w / 2 + 0.5) * width, (0.5 - row(1) / w / 2) * height];
}

import type { Vec3 } from "./camera";

export type Quaternion = [number, number, number, number];

/** A turned box, as Rust reports it. */
export type Box = {
  center: Vec3;
  half: Vec3;
  orientation: Quaternion;
  /** Floor and walls do not move. */
  fixed: boolean;
  color: Vec3;
  label?: string;
};

/** Corner numbers use one bit per axis, so the ends of an edge differ in exactly one bit. */
export const edges: [number, number][] = Array.from({ length: 8 }, (_, corner) => corner).flatMap(
  (corner) => [1, 2, 4].filter((bit) => !(corner & bit)).map((bit) => [corner, corner | bit]),
) as [number, number][];

export function cornersOf({ center, half, orientation }: Box): Vec3[] {
  return Array.from({ length: 8 }, (_, corner) => {
    const local = half.map((size, axis) => (corner & (1 << axis) ? size : -size)) as Vec3;
    const turned = rotate(local, orientation);
    return turned.map((value, axis) => value + center[axis]!) as Vec3;
  });
}

function rotate(vector: Vec3, [x, y, z, w]: Quaternion): Vec3 {
  const axis: Vec3 = [x, y, z];
  const twice = cross(axis, vector).map((value) => 2 * value) as Vec3;
  const again = cross(axis, twice);
  return vector.map((value, at) => value + w * twice[at]! + again[at]!) as Vec3;
}

const cross = (a: Vec3, b: Vec3): Vec3 => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];

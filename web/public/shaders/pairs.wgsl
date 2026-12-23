struct Aabb {
  min: vec4<f32>,
  max: vec4<f32>,
}

struct Params {
  object_count: u32,
  word_count: u32,
  _padding0: u32,
  _padding1: u32,
}

@group(0) @binding(0) var<storage, read> aabbs: array<Aabb>;
@group(0) @binding(1) var<storage, read_write> hits: array<atomic<u32>>;
@group(0) @binding(2) var<uniform> params: Params;

fn overlaps(left: Aabb, right: Aabb) -> bool {
  return left.min.x <= right.max.x && left.max.x >= right.min.x
    && left.min.y <= right.max.y && left.max.y >= right.min.y
    && left.min.z <= right.max.z && left.max.z >= right.min.z;
}

fn pair_index(left: u32, right: u32, count: u32) -> u32 {
  return (left * (2u * count - left - 1u)) / 2u + (right - left - 1u);
}

@compute @workgroup_size(8, 8, 1)
fn main(@builtin(global_invocation_id) id: vec3<u32>) {
  let left = id.x;
  let right = id.y;
  if (left >= params.object_count || right >= params.object_count || left >= right) {
    return;
  }

  if (overlaps(aabbs[left], aabbs[right])) {
    let index = pair_index(left, right, params.object_count);
    let word = index / 32u;
    if (word < params.word_count) {
      atomicOr(&hits[word], 1u << (index % 32u));
    }
  }
}

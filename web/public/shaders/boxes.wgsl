struct Body {
  center: vec4<f32>,
  half: vec4<f32>,
  orientation: vec4<f32>,
  color: vec4<f32>,
}

struct VertexInput {
  @location(0) position: vec3<f32>,
  @location(1) normal: vec3<f32>,
}

struct VertexOutput {
  @builtin(position) clip_position: vec4<f32>,
  @location(0) normal: vec3<f32>,
  @location(1) color: vec4<f32>,
}

@group(0) @binding(0) var<uniform> view_projection: mat4x4<f32>;
@group(0) @binding(1) var<storage, read> bodies: array<Body>;

fn rotate_by_quaternion(vector: vec3<f32>, orientation: vec4<f32>) -> vec3<f32> {
  let twice_cross = 2.0 * cross(orientation.xyz, vector);
  return vector + orientation.w * twice_cross + cross(orientation.xyz, twice_cross);
}

@vertex
fn vs_main(input: VertexInput, @builtin(instance_index) instance: u32) -> VertexOutput {
  let body = bodies[instance];
  let local = input.position * body.half.xyz;
  let world = body.center.xyz + rotate_by_quaternion(local, body.orientation);
  var output: VertexOutput;
  output.clip_position = view_projection * vec4<f32>(world, 1.0);
  output.normal = rotate_by_quaternion(input.normal, body.orientation);
  output.color = body.color;
  return output;
}

@fragment
fn fs_main(input: VertexOutput) -> @location(0) vec4<f32> {
  let light_direction = normalize(vec3<f32>(0.45, 0.8, 0.55));
  let light = 0.34 + 0.66 * max(dot(normalize(input.normal), light_direction), 0.0);
  return vec4<f32>(input.color.rgb * light, input.color.a);
}

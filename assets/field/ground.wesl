import bevy_pbr::render::{
    pbr_fragment::pbr_input_from_standard_material,
    forward_io::{VertexOutput, FragmentOutput},
    pbr_functions::{apply_pbr_lighting, main_pass_post_lighting_processing},
};

@group(constants::MATERIAL_BIND_GROUP) @binding(100) var turf: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(101) var turf_sampler: sampler;

@fragment
fn fragment(in: VertexOutput, @builtin(front_facing) front: bool) -> FragmentOutput {
    var p = pbr_input_from_standard_material(in, front);
    let xy = in.world_position.xz;
    let footprint = length(fwidth(xy));
    let base = p.material.base_color.rgb;
    // A colour mask leaves roofs, water, roads and bare soil alone.
    let mask = smoothstep(-0.009,0.03,base.g - max(base.b,base.r*0.88));
    // Unwrapped coordinates give the sampler a continuous pixel footprint.
    let rot = vec2(xy.x*0.8-xy.y*0.6,xy.x*0.6+xy.y*0.8);
    let fine = textureSample(turf,turf_sampler,xy/9.5).g;
    let coarse = textureSample(turf,turf_sampler,rot/38.0).g;
    let meadow = textureSample(turf,turf_sampler,vec2(xy.y,-xy.x)/117.0).g;
    let warp = sin(xy.y*0.052)+0.35*sin(xy.x*0.17+xy.y*0.08);
    let rows = sin(3.4*xy.x+warp)*0.075*(1.0-smoothstep(0.09,0.61,footprint));
    let detail = (fine-0.119)*8.0 + (coarse-0.119)*4.6 + (meadow-0.119)*1.9;
    let strength = mask*(1.0-smoothstep(0.48,1.9,footprint));
    let variation = clamp(detail+rows,-0.44,0.46);
    let tint = mix(vec3(0.81,0.93,0.83),vec3(1.06,1.02,0.72),smoothstep(0.06,0.19,meadow));
    p.material.base_color = vec4(base*mix(vec3(1.0),tint*(1.0+variation),strength),1.0);
    // Restrained micro relief fades with distance to avoid specular sparkle.
    let slope = clamp(vec2(fine-coarse,coarse-meadow),vec2(-0.065),vec2(0.065));
    p.N = normalize(p.N + vec3(slope.x,0.0,slope.y)*strength*1.75);
    var out: FragmentOutput;
    out.color = main_pass_post_lighting_processing(p,apply_pbr_lighting(p));
    return out;
}

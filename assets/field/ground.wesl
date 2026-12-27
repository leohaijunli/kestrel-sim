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
    let fine = textureSampleLevel(turf,turf_sampler,fract(xy/4.8),0.0).g;
    let coarse = textureSampleLevel(turf,turf_sampler,fract(vec2(xy.x+xy.y,xy.y-xy.x)/25.0),0.0).g;
    let grain = (fine-0.119)*7.8*(1.0-smoothstep(0.035,0.24,footprint))
              + (coarse-0.119)*5.6*(1.0-smoothstep(0.15,0.95,footprint));
    // Keep crop rows out of the distance field and break up repeated turf.
    let meadow = textureSampleLevel(turf,turf_sampler,fract(vec2(xy.x*0.8-xy.y*0.6,xy.x*0.6+xy.y*0.8)/84.0),0.0).g;
    let broad = clamp((meadow-0.119)*1.25,-0.14,0.14);
    let tracks = 0.035*sin(xy.x*2.65+sin(xy.y*0.034)*0.27)*(1.0-smoothstep(0.12,0.65,footprint));
    let strength = mask*(1.0-smoothstep(0.42,1.2,footprint));
    p.material.base_color = vec4(base*mix(vec3(1.0),vec3(0.98,1.02,0.86)*clamp(1.0+0.78*grain+tracks+broad,0.55,1.58),strength),1.0);
    var out: FragmentOutput;
    out.color = main_pass_post_lighting_processing(p,apply_pbr_lighting(p));
    return out;
}

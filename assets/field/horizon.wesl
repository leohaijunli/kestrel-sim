import bevy_pbr::render::{
    pbr_fragment::pbr_input_from_standard_material,
    forward_io::{VertexOutput, FragmentOutput},
    mesh_view_bindings::view,
    pbr_functions::{apply_pbr_lighting, main_pass_post_lighting_processing},
};

@group(constants::MATERIAL_BIND_GROUP) @binding(100) var overview: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(101) var satellite_sampler: sampler;
@group(constants::MATERIAL_BIND_GROUP) @binding(102) var detail: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(103) var<uniform> origin: vec4<f32>;

@group(constants::MATERIAL_BIND_GROUP) @binding(104) var<uniform> sectors: array<vec4<f32>,9>;

@fragment
fn fragment(in: VertexOutput, @builtin(front_facing) front: bool) -> FragmentOutput {
    var p = pbr_input_from_standard_material(in, front);
    let xy = in.world_position.xz;
    let d = distance(view.world_position.xyz,in.world_position.xyz);
    let uv = xy / 54000.0 + vec2(0.5);
    // Grazing angles can project a pixel hundreds of metres along the ray.
    // Choose the overview mip from the short axis and filter separately along the long one.
    let dx = dpdx(xy);
    let dy = dpdy(xy);
    let major = select(dy,dx,length(dx)>length(dy));
    let minor = abs(dx.x*dy.y - dx.y*dy.x)/max(length(major),0.001);
    let level = max(0.0,log2(max(minor,1.0)/13.18));
    let step_m = major * min(0.32, 12.0/max(length(major),0.001));
    let offset = step_m / 54000.0;
    var rgb = textureSampleLevel(overview,satellite_sampler,uv,level).rgb * 0.5
        + (textureSampleLevel(overview,satellite_sampler,uv-offset,level).rgb
        + textureSampleLevel(overview,satellite_sampler,uv+offset,level).rgb)*0.25;
    for (var k = 0u; k < 9u; k++) {
        let cell = sectors[k];
        if cell.z == 0.0 { break; }
        if all(abs(xy - cell.xy) < vec2(299.99)) { discard; }
    }
    let edge = max(abs(xy.x),abs(xy.y));
    if textureDimensions(detail).x > 1u && d < 9000.0 {
        let local = (xy-origin.xy)/6160.0 + vec2(0.5);
        let delta = step_m / 6160.0;
        let fine = textureSampleLevel(detail,satellite_sampler,local,0.0).rgb*0.5
            + (textureSampleLevel(detail,satellite_sampler,local-delta,0.0).rgb
            + textureSampleLevel(detail,satellite_sampler,local+delta,0.0).rgb)*0.25;
        let weight = smoothstep(1500.0,1770.0,edge)*(1.0-smoothstep(6000.0,9000.0,d))
            * (1.0-smoothstep(10.0,20.0,minor));
        rgb = mix(rgb,fine,weight);
    }
    p.material.base_color = vec4(p.material.base_color.rgb*rgb,1.0);
    var out: FragmentOutput;
    out.color = main_pass_post_lighting_processing(p,apply_pbr_lighting(p));
    return out;
}

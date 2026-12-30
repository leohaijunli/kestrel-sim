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
    var rgb = vec3(0.0);
    if origin.z > 0.5 {
        // High-resolution sector. Derivatives follow the camera even at grazing angles.
        let photo_uv = clamp((xy-origin.xy)/600.0+vec2(0.5),vec2(0.0007),vec2(0.9993));
        let color = textureSampleGrad(overview,satellite_sampler,photo_uv,dx/600.0,dy/600.0).rgb;
        let spread = max(1.15,minor*2.2);
        let lod = log2(spread*f32(textureDimensions(overview).x)/600.0);
        let mean_rgb = textureSampleLevel(overview,satellite_sampler,photo_uv,lod).rgb;
        let band = clamp(color-mean_rgb,-0.23*color,0.23*color);
        let land = smoothstep(-18.5,-16.0,in.world_position.y);
        let contrast = 0.88*land*(1.0-smoothstep(0.6,2.0,minor));
        rgb = color + contrast*band;
    } else {
        rgb = textureSampleLevel(overview,satellite_sampler,uv,level).rgb * 0.5
            + (textureSampleLevel(overview,satellite_sampler,uv-offset,level).rgb
            + textureSampleLevel(overview,satellite_sampler,uv+offset,level).rgb)*0.25;
        for (var k = 0u; k < 9u; k++) {
            let cell = sectors[k];
            if cell.z == 0.0 { break; }
            if all(abs(xy - cell.xy) <= vec2(300.0)) { discard; }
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
    }
    p.material.base_color = vec4(p.material.base_color.rgb*rgb,1.0);
    // Saanich sea level is 19.11 m below the launch datum. Use a single
    // world-space response across the orthophoto and Sentinel footprints.
    let sea_m = in.world_position.y + 19.11;
    let sea_rgb = p.material.base_color.rgb;
    // Low fields can be below the tidal datum. Require a cyan signature
    // on the fine imagery and trust the hydro-flattened DEM offshore.
    let blue = smoothstep(0.08,0.35,(min(sea_rgb.g,sea_rgb.b)-sea_rgb.r)/max(0.02,sea_rgb.g));
    let water_weight = select(1.0,blue,origin.z > 0.5);
    let sea_mask = (1.0-smoothstep(0.22,1.7,sea_m))*water_weight;
    if sea_mask>0.001 {
        let ray = view.world_position.xyz-in.world_position.xyz;
        let range_m = max(1.0,length(ray));
        let grazing = pow(1.0-clamp(abs(ray.y)/range_m,0.0,1.0),4.0);
        let crest = sin(dot(xy,vec2(0.38,1.16))+sin(xy.x*0.33))*
            sin(dot(xy,vec2(0.17,-0.68))) * (1.0-smoothstep(160.0,830.0,range_m));
        let water = mix(vec3(0.023,0.105,0.126),vec3(0.09,0.163,0.201),grazing);
        p.material.base_color = vec4(mix(sea_rgb,water*(1.0+0.052*crest),sea_mask),1.0);
        p.N = normalize(mix(p.N,vec3(crest*0.018,1.0,crest*0.035),sea_mask));
        p.material.perceptual_roughness = mix(p.material.perceptual_roughness,0.41,sea_mask);
    }
    var out: FragmentOutput;
    out.color = main_pass_post_lighting_processing(p,apply_pbr_lighting(p));
    return out;
}

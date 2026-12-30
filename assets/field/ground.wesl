import bevy_pbr::render::{
    pbr_fragment::pbr_input_from_standard_material,
    mesh_view_bindings::view,
    forward_io::{VertexOutput, FragmentOutput},
    pbr_functions::{apply_pbr_lighting, main_pass_post_lighting_processing},
};

@group(constants::MATERIAL_BIND_GROUP) @binding(100) var turf: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(101) var turf_sampler: sampler;

@group(constants::MATERIAL_BIND_GROUP) @binding(102) var cover_map: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(103) var cover_sampler: sampler;

@group(constants::MATERIAL_BIND_GROUP) @binding(104) var sod: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(105) var sod_data: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(106) var earth: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(107) var earth_data: texture_2d<f32>;

@group(constants::MATERIAL_BIND_GROUP) @binding(108) var satellite: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(109) var<uniform> satellite_tint: vec4<f32>;

@group(constants::MATERIAL_BIND_GROUP) @binding(110) var<uniform> recovery: f32;

@group(constants::MATERIAL_BIND_GROUP) @binding(111) var orbit_rgb: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(112) var streamed: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(114) var<uniform> sectors: array<vec4<f32>,9>;
@group(constants::MATERIAL_BIND_GROUP) @binding(113) var<uniform> patch_center: vec2<f32>;

@fragment
fn fragment(in: VertexOutput, @builtin(front_facing) front: bool) -> FragmentOutput {
    var p = pbr_input_from_standard_material(in, front);
    let xy = in.world_position.xz;
    let footprint = length(fwidth(xy));
    var base = p.material.base_color.rgb;
    // Local, north-up 800 m orthophoto inset. Blend well inside the image
    // boundary, keeping the repeating detail sampler away from its seams.
    let relative = xy - vec2(600.0,90.0);
    var inset = 0.0;
    if textureDimensions(orbit_rgb).x == 4096u {
        inset = 1.0-smoothstep(322.0,392.0,max(abs(relative.x),abs(relative.y)));
        let photo = textureSample(orbit_rgb,turf_sampler,relative/800.0+vec2(0.5)).rgb;
        base = mix(base,photo*satellite_tint.rgb,inset);
    }
    if textureDimensions(streamed).x == 2048u {
        let local_offset = xy - patch_center;
        let weight = (1.0-smoothstep(150.0,195.0,max(abs(local_offset.x),abs(local_offset.y))))
            * (1.0-smoothstep(1440.0,1490.0,max(abs(xy.x),abs(xy.y))));
        let extra = textureSample(streamed,turf_sampler,local_offset/400.0+vec2(0.5)).rgb;
        base = mix(base,extra*satellite_tint.rgb,weight);
        inset = max(inset,weight);
    }
    // A colour mask leaves roofs, water, roads and bare soil alone.
    let mask = smoothstep(-0.009,0.03,base.g - max(base.b,base.r*0.88));
    // Unwrapped coordinates give the sampler a continuous pixel footprint.
    let rot = vec2(xy.x*0.8-xy.y*0.6,xy.x*0.6+xy.y*0.8);
    let fine = textureSample(turf,turf_sampler,xy/9.5).g;
    // Use a continuous, world-space warp rather than identical field tiles.
    let offset = vec2(sin(xy.y*0.083+xy.x*0.045),sin(xy.x*0.057-xy.y*0.027));
    let coarse = textureSample(turf,turf_sampler,(rot+offset*2.6)/38.0).g;
    let meadow = textureSample(turf,turf_sampler,(vec2(xy.y,-xy.x)+offset*5.3)/117.0).g;
    let aerial = textureSample(turf,turf_sampler,(xy+offset*8.0)/263.0).g;
    let far_weight = smoothstep(0.065,0.42,footprint);
    let cover = textureSampleLevel(cover_map,cover_sampler,xy/1024.0+vec2(0.5),0.0).rg;
    let edge = max(abs(xy.x),abs(xy.y));
    let roots = cover.r*(1.0-smoothstep(490.0,511.0,edge));
    // Follow the surveyed field margin. Leave breaks beyond the ditch ends.
    let farm = cover.g*smoothstep(-232.0,-225.0,xy.x)*(1.0-smoothstep(-96.0,-85.0,xy.x));
    let lane = xy.y+194.1+0.38*sin(xy.x*0.064)+0.14*sin(xy.x*0.14);
    let near_weight = 1.0-smoothstep(0.2,0.85,footprint);
    let verge = farm*near_weight*(1.0-smoothstep(1.54,2.42,abs(lane)+0.85*(coarse-0.12)));
    let wheel = 1.0-smoothstep(0.12,0.38+0.4*footprint,abs(abs(lane)-0.84));
    let detail = (fine-0.119)*8.0 + (coarse-0.119)*4.6 + (meadow-0.119)*1.9;
    let strength = mask*(1.0-smoothstep(0.48,1.9,footprint));
    let macro_detail = (aerial-0.119)*3.1 + (meadow-0.119)*3.6 + (coarse-0.119)*2.5;
    // Avoid magnifying blades of grass to field size in banked views.
    let altitude_mix = smoothstep(0.055,0.24,footprint);
    let variation = clamp(mix(detail,macro_detail,far_weight),-0.36,0.39)
        * (1.0-0.80*altitude_mix) * (1.0-0.55*inset);
    let tint = mix(vec3(0.81,0.93,0.83),vec3(1.06,1.02,0.72),smoothstep(0.06,0.19,meadow));
    let pasture = mix(tint,vec3(0.86,1.0,0.88),far_weight*0.48);
    let grass = base*mix(vec3(1.0),mix(pasture,vec3(1.0),0.75*altitude_mix)*(1.0+variation),strength);
    let gravel = vec3(0.225,0.182,0.116)*clamp(1.0+detail*0.68,0.65,1.32);
    let surface = mix(grass,gravel,verge*(0.26+0.55*wheel));
    // Use the same root footprints as the placed clumps. A second, smaller
    // turf scale breaks up the transition to exposed soil around the roots.
    let litter = textureSample(turf,turf_sampler,rot/2.4).g;
    let soil = mix(surface,surface*vec3(0.95,0.78,0.67),roots);
    let flecks = clamp((litter-0.119)*4.5,-0.28,0.32);
    p.material.base_color = vec4(soil*(1.0+roots*(flecks-0.43)),1.0);
    // Restrained micro relief fades with distance to avoid specular sparkle.
    let slope = clamp(vec2(fine-coarse,coarse-meadow),vec2(-0.065),vec2(0.065));
    p.N = normalize(p.N + vec3(slope.x,0.0,slope.y)*strength*1.75*(1.0-altitude_mix));
    // Flat field UVs: metres east and south. Use a second, rotated 2 m
    // footprint to suppress repetition without stretching the scans.
    if textureDimensions(sod).x > 1u && textureDimensions(sod_data).x > 1u &&
       textureDimensions(earth).x > 1u && textureDimensions(earth_data).x > 1u {
        let a = xy * 0.5;
        let b = rot * 0.5 + vec2(0.29,0.17);
        let cross = smoothstep(0.06,0.16,coarse + 0.4*(meadow-0.12));
        let sod_rgb = mix(textureSample(sod,turf_sampler,a).rgb,
                          textureSample(sod,turf_sampler,b).rgb,cross);
        let dirt_rgb = textureSample(earth,turf_sampler,xy).rgb;
        let na = textureSample(sod_data,turf_sampler,a);
        let nb = textureSample(sod_data,turf_sampler,b);
        let nd = textureSample(earth_data,turf_sampler,xy);
        let bn = nb.xy*2.0-1.0;
        let turf_n = mix(na.xy*2.0-1.0,vec2(0.8*bn.x+0.6*bn.y,0.8*bn.y-0.6*bn.x),cross);
        let pad = 1.0-smoothstep(0.9,3.8,length(xy)+3.2*(coarse-0.12));
        let wear = 0.1+pad*0.46+roots*0.58+verge*wheel*0.84;
        let exposed = smoothstep(0.02,0.94,wear+1.9*(0.12-fine)+0.45*(0.86-na.z));
        let data = mix(mix(na,nb,cross),nd,exposed);
        let color = mix(sod_rgb,dirt_rgb,exposed);
        let amount = max(mask,verge)*(1.0-smoothstep(0.032,0.32,footprint));
        let local = color*(0.76+0.24*data.z)*(0.87+0.22*clamp(base.g*4.0,0.0,1.0));
        p.material.base_color = vec4(mix(p.material.base_color.rgb,local*(1.0-0.46*roots),amount*0.91),1.0);
        let n = mix(turf_n,nd.xy*2.0-1.0,exposed);
        p.N = normalize(p.N + vec3(n.x,0.0,-n.y)*amount*0.68);
        p.material.perceptual_roughness = clamp(p.material.perceptual_roughness+amount*(data.w-0.9),0.26,1.0);
    }
    // The satellite mesh and the inner band sample the same AEQD footprint.
    // Pin both endpoints so the irregular blend never crosses the tile edge.
    if textureDimensions(satellite).x > 1u {
        let uv = xy / 54000.0 + vec2(0.5);
        let dx = dpdx(xy);
        let dy = dpdy(xy);
        let major = select(dy,dx,length(dx)>length(dy));
        let minor = abs(dx.x*dy.y-dx.y*dy.x)/max(length(major),0.001);
        let level = max(0.0,log2(max(minor,1.0)/13.18));
        let tap = major * min(0.32,12.0/max(length(major),0.001)) / 54000.0;
        let far_rgb = (textureSampleLevel(satellite,turf_sampler,uv,level).rgb*0.5
            + (textureSampleLevel(satellite,turf_sampler,uv-tap,level).rgb
            + textureSampleLevel(satellite,turf_sampler,uv+tap,level).rgb)*0.25)*satellite_tint.rgb;
        // Retain the local orthophoto near a streamed neighbour. Fade only
        // toward edges that still meet the coarse Sentinel overview.
        var resident = 0.0;
        for (var k = 0u; k < 9u; k++) {
            let cell = sectors[k];
            if cell.z == 0.0 { break; }
            let delta = max(abs(xy-cell.xy)-vec2(300.0),vec2(0.0));
            resident = max(resident,1.0-smoothstep(0.0,485.0,length(delta)));
        }
        let w = smoothstep(1060.0,1490.0,edge)*(1.0-max(resident,inset));
        let blend = w + w*(1.0-w)*clamp((aerial-0.119)*3.0,-0.36,0.36);
        p.material.base_color = vec4(mix(p.material.base_color.rgb,far_rgb,blend),1.0);
    }
    if recovery > 0.5 {
        // Eastbound belly landing lane. Paint follows the surface with no overlay z-fighting.
        let local = xy-vec2(125.0,80.0);
        let width = max(0.12,0.5*footprint);
        let inside = 1.0-smoothstep(-width,width,max(abs(local.x)-125.0,abs(local.y)-30.0));
        let cut = 0.93+0.06*tanh(6.0*sin(local.y*0.65));
        let grass = vec3(0.128,0.207,0.066)*cut*(0.75+coarse+fine);
        let threshold = abs(abs(local.x)-119.0)<2.6 && abs(local.y)<22.0 && fract(local.y/5.0)<0.54;
        let dash = abs(local.y)<0.48 && fract(local.x/15.0)<0.48 && abs(local.x)<108.0;
        let edge_mark = abs(abs(local.y)-28.0)<0.42;
        let paint = select(grass,vec3(0.76,0.79,0.68),threshold || dash || edge_mark);
        p.material.base_color = vec4(mix(p.material.base_color.rgb,paint,inside),1.0);
    }
    // Saanich sea level is 19.11 m below the launch datum. Use a single
    // world-space response across the orthophoto and Sentinel footprints.
    let sea_m = in.world_position.y + 19.11;
    let sea_rgb = p.material.base_color.rgb;
    // Low fields can be below the tidal datum. Require a cyan signature
    // on the fine imagery and trust the hydro-flattened DEM offshore.
    let blue = smoothstep(0.08,0.35,(min(sea_rgb.g,sea_rgb.b)-sea_rgb.r)/max(0.02,sea_rgb.g));
    let water_weight = select(1.0,blue,true);
    let sea_mask = (1.0-smoothstep(0.22,1.7,sea_m))*water_weight;
    if textureDimensions(satellite).x > 1u && sea_mask>0.001 {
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

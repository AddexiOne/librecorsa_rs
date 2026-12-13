// LibreCorsa 3D: one lit pass for everything (circuit surfaces, cars, scenery), the sky, the sun's shadow map and the
// GT7 tone mapping post pass. The look follows the web game's golden-hour environment (golden-hour-environment.ts):
// a low warm sun 14 deg up, a hazy amber horizon, exponential-squared fog, and Polyphony's GT7 tone curve.

struct Globals {
    view_proj: mat4x4<f32>,
    inv_view_proj: mat4x4<f32>,
    light_vp: mat4x4<f32>,
    cam_pos: vec4<f32>,
    // xyz towards the sun, w = intensity
    sun_dir: vec4<f32>,
    sun_color: vec4<f32>,
    sky_zenith: vec4<f32>,
    // The horizon haze (also the fog's colour)
    sky_horizon: vec4<f32>,
    fill_sky: vec4<f32>,
    fill_ground: vec4<f32>,
    // fog density, exposure, time (s), shadow strength
    params: vec4<f32>,
    // cloud cover, wetness, vignette, environment intensity
    params2: vec4<f32>,
};

struct Draw {
    model: mat4x4<f32>,
    // rgb multiplies the albedo, a scales emissive surfaces
    tint: vec4<f32>,
    extra: vec4<f32>,
};

@group(0) @binding(0) var<uniform> g: Globals;
@group(0) @binding(1) var surf_tex: texture_2d_array<f32>;
@group(0) @binding(2) var surf_smp: sampler;
@group(0) @binding(3) var shadow_tex: texture_depth_2d;
@group(0) @binding(4) var shadow_smp: sampler_comparison;
@group(1) @binding(0) var<uniform> d: Draw;

const PI: f32 = 3.14159265;

struct VIn {
    @location(0) pos: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) uv: vec2<f32>,
    @location(3) color: vec3<f32>,
    @location(4) mat: vec4<f32>,
};

struct VOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) world: vec3<f32>,
    @location(1) normal: vec3<f32>,
    @location(2) uv: vec2<f32>,
    @location(3) color: vec3<f32>,
    @location(4) @interpolate(flat) mat: vec4<f32>,
    @location(5) local: vec3<f32>,
};

@vertex
fn vs_main(v: VIn) -> VOut {
    var o: VOut;
    let w = d.model * vec4<f32>(v.pos, 1.0);
    o.world = w.xyz;
    o.clip = g.view_proj * w;
    o.normal = normalize((d.model * vec4<f32>(v.normal, 0.0)).xyz);
    o.uv = v.uv;
    o.color = v.color * d.tint.rgb;
    o.mat = v.mat;
    o.local = v.pos;
    return o;
}

// ---------------------------------------------------------------------------------------------------------------
// Noise
// ---------------------------------------------------------------------------------------------------------------

fn hash21(p: vec2<f32>) -> f32 {
    var q = fract(p * vec2<f32>(123.34, 456.21));
    q += dot(q, q + 45.32);
    return fract(q.x * q.y);
}

fn hash31(p: vec3<f32>) -> f32 {
    var q = fract(p * 0.1031);
    q += dot(q, q.zyx + 31.32);
    return fract((q.x + q.y) * q.z);
}

fn vnoise(p: vec2<f32>) -> f32 {
    let i = floor(p);
    let f = fract(p);
    let u = f * f * (3.0 - 2.0 * f);
    let a = hash21(i);
    let b = hash21(i + vec2<f32>(1.0, 0.0));
    let c = hash21(i + vec2<f32>(0.0, 1.0));
    let e = hash21(i + vec2<f32>(1.0, 1.0));
    return mix(mix(a, b, u.x), mix(c, e, u.x), u.y);
}

fn fbm(p0: vec2<f32>) -> f32 {
    var p = p0;
    var s = 0.0;
    var a = 0.5;
    for (var i = 0; i < 5; i++) {
        s += a * vnoise(p);
        p = p * 2.03 + vec2<f32>(17.1, 9.7);
        a *= 0.5;
    }
    return s;
}

// ---------------------------------------------------------------------------------------------------------------
// Sky
// ---------------------------------------------------------------------------------------------------------------

fn sky_color(dir: vec3<f32>, with_sun: bool) -> vec3<f32> {
    let sun = normalize(g.sun_dir.xyz);
    let h = clamp(dir.y, -1.0, 1.0);
    let up = max(h, 0.0);
    let mu = dot(dir, sun);
    // Zenith blue to the warm haze at the horizon
    // Three stops: the warm haze, a pale clear band a little up, the zenith's blue
    let pale = vec3<f32>(0.56, 0.68, 0.86) * (0.6 + 0.4 * dot(g.sky_horizon.rgb, vec3<f32>(0.33)) / 0.58);
    var col = mix(g.sky_horizon.rgb, pale, smoothstep(0.0, 0.28, up));
    col = mix(col, g.sky_zenith.rgb, smoothstep(0.18, 0.9, up));
    // Forward scattering about the sun, strongest low down
    let glow = pow(max(mu, 0.0), 6.0) * (1.0 - up) * (1.0 - up);
    col += g.sun_color.rgb * (0.55 * glow + 0.35 * pow(max(mu, 0.0), 48.0));
    // The side away from the sun a touch cooler and darker
    col *= 1.0 - 0.12 * max(-mu, 0.0) * (1.0 - up);
    // Clouds: a layer 1.6 km up, lit warm from the low sun
    let cover = g.params2.x;
    if (h > 0.01) {
        let t = 1600.0 / h;
        let p = g.cam_pos.xz + dir.xz * t;
        let drift = vec2<f32>(g.params.z * 3.0, g.params.z * 1.2);
        let n = fbm((p + drift) * 0.00042);
        let dens = smoothstep(0.62 - 0.3 * cover, 0.88 - 0.2 * cover, n);
        let edge = fbm((p + drift) * 0.0013 + 3.1);
        let lit = mix(g.sky_horizon.rgb * 1.05, g.sun_color.rgb * 1.25, clamp(0.35 + 0.65 * pow(max(mu, 0.0), 3.0) + 0.3 * edge, 0.0, 1.0));
        let shade = mix(lit, g.sky_horizon.rgb * 0.55, dens * 0.5);
        let fade = smoothstep(0.01, 0.16, h);
        col = mix(col, shade, dens * fade * 0.92);
    }
    // Below the horizon: the haze over distant ground
    if (h < 0.0) {
        col = mix(g.sky_horizon.rgb, g.fill_ground.rgb * 0.6, smoothstep(0.0, 0.25, -h));
    }
    if (with_sun) {
        // The sun's disc (its radiance capped as the web game's SUN_DISC_MAX_RADIANCE)
        let disc = smoothstep(0.99985, 0.99993, mu);
        col += g.sun_color.rgb * disc * 30.0;
    }
    return col;
}

// ---------------------------------------------------------------------------------------------------------------
// Shading
// ---------------------------------------------------------------------------------------------------------------

fn shadow_at(world: vec3<f32>, n: vec3<f32>) -> f32 {
    if (g.params.w <= 0.0) {
        return 1.0;
    }
    let p = g.light_vp * vec4<f32>(world + n * 0.04, 1.0);
    let ndc = p.xyz / p.w;
    let uv = vec2<f32>(ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5);
    if (uv.x <= 0.0 || uv.x >= 1.0 || uv.y <= 0.0 || uv.y >= 1.0 || ndc.z >= 1.0) {
        return 1.0;
    }
    let texel = 1.0 / vec2<f32>(textureDimensions(shadow_tex));
    var s = 0.0;
    for (var y = -1; y <= 1; y++) {
        for (var x = -1; x <= 1; x++) {
            s += textureSampleCompareLevel(shadow_tex, shadow_smp, uv + vec2<f32>(f32(x), f32(y)) * texel * 1.25, ndc.z - 0.0008);
        }
    }
    s /= 9.0;
    // Fade out at the edge of the map
    let edge = max(abs(ndc.x), abs(ndc.y));
    let fade = smoothstep(0.85, 1.0, edge);
    return mix(1.0 - g.params.w * (1.0 - s), 1.0, fade);
}

fn d_ggx(nh: f32, a: f32) -> f32 {
    let a2 = a * a;
    let k = nh * nh * (a2 - 1.0) + 1.0;
    return a2 / (PI * k * k + 1e-6);
}

fn g_smith(nv: f32, nl: f32, rough: f32) -> f32 {
    let k = (rough + 1.0) * (rough + 1.0) / 8.0;
    return (nv / (nv * (1.0 - k) + k)) * (nl / (nl * (1.0 - k) + k));
}

fn f_schlick(f0: vec3<f32>, c: f32) -> vec3<f32> {
    return f0 + (1.0 - f0) * pow(1.0 - c, 5.0);
}

fn f_schlick_rough(f0: vec3<f32>, c: f32, rough: f32) -> vec3<f32> {
    return f0 + (max(vec3<f32>(1.0 - rough), f0) - f0) * pow(1.0 - c, 5.0);
}

struct Surface {
    albedo: vec3<f32>,
    n: vec3<f32>,
    rough: f32,
    metal: f32,
    emissive: vec3<f32>,
    clearcoat: f32,
    translucency: f32,
    ao: f32,
};

fn light(s: Surface, world: vec3<f32>, shadow: f32) -> vec3<f32> {
    let v = normalize(g.cam_pos.xyz - world);
    let l = normalize(g.sun_dir.xyz);
    let n = s.n;
    let nl = max(dot(n, l), 0.0);
    let nv = max(dot(n, v), 1e-3);
    let h = normalize(v + l);
    let nh = max(dot(n, h), 0.0);
    let vh = max(dot(v, h), 0.0);
    let rough = clamp(s.rough, 0.04, 1.0);
    let a = rough * rough;
    let f0 = mix(vec3<f32>(0.04), s.albedo, s.metal);
    let f = f_schlick(f0, vh);
    let spec = d_ggx(nh, a) * g_smith(nv, nl, rough) * f / (4.0 * nv * max(nl, 1e-3) + 1e-4);
    let kd = (1.0 - f) * (1.0 - s.metal);
    let sun = g.sun_color.rgb * g.sun_dir.w;
    var col = (kd * s.albedo / PI + spec) * sun * nl * shadow;
    // Light through leaves seen against the sun
    col += s.albedo * sun * s.translucency * max(dot(-n, l), 0.0) * 0.25 * shadow;

    // Sky and ground fill (the hemisphere light), and the sky's environment
    let hemi = mix(g.fill_ground.rgb, g.fill_sky.rgb, n.y * 0.5 + 0.5) * g.fill_sky.a;
    let env_diffuse = mix(g.fill_ground.rgb * 0.55, mix(g.sky_horizon.rgb, g.sky_zenith.rgb, 0.6) * 0.75, n.y * 0.5 + 0.5);
    col += kd * s.albedo * (hemi + env_diffuse * g.params2.w) * s.ao;

    let r = reflect(-v, n);
    let fr = f_schlick_rough(f0, nv, rough);
    // Rough surfaces see a blurred sky: blend toward the average
    let sharp = sky_color(normalize(vec3<f32>(r.x, max(r.y, -0.2), r.z)), false);
    let blurred = mix(g.fill_ground.rgb * 0.5, mix(g.sky_horizon.rgb, g.sky_zenith.rgb, 0.5), clamp(r.y * 0.5 + 0.5, 0.0, 1.0));
    let env = mix(sharp, blurred, clamp(rough * 1.3, 0.0, 1.0));
    // Reflections of the ground are darker than the sky's, and occluded in shadow a little
    let horizon_occ = clamp(1.0 + 1.6 * dot(r, n), 0.0, 1.0);
    col += env * fr * g.params2.w * horizon_occ * s.ao * mix(0.6, 1.0, shadow);

    // Clear coat (paint and carbon): a second, glossy lobe
    if (s.clearcoat > 0.0) {
        let fc = f_schlick(vec3<f32>(0.04), nv) * s.clearcoat;
        let cc_spec = d_ggx(nh, 0.03 * 0.03 + 0.002) * g_smith(nv, nl, 0.08) * 0.04 / (4.0 * nv * max(nl, 1e-3) + 1e-4);
        col = col * (1.0 - fc.x) + (cc_spec * sun * nl * shadow) * s.clearcoat + sharp * fc * horizon_occ;
    }
    return col + s.emissive;
}

fn apply_fog(col: vec3<f32>, world: vec3<f32>) -> vec3<f32> {
    let to = world - g.cam_pos.xyz;
    let dist = length(to);
    let dir = to / max(dist, 1e-3);
    let k = dist * g.params.x;
    let f = 1.0 - exp(-k * k);
    let sun = normalize(g.sun_dir.xyz);
    let inscatter = g.sky_horizon.rgb + g.sun_color.rgb * 0.35 * pow(max(dot(dir, sun), 0.0), 8.0);
    return mix(col, inscatter, f);
}

// A tangent-space normal from the surface textures, put on `n` with the screen-space frame
fn perturb(n: vec3<f32>, world: vec3<f32>, uv: vec2<f32>, duvx: vec2<f32>, duvy: vec2<f32>, dpx: vec3<f32>, dpy: vec3<f32>, tn: vec2<f32>, strength: f32) -> vec3<f32> {
    let dp2perp = cross(dpy, n);
    let dp1perp = cross(n, dpx);
    let t = dp2perp * duvx.x + dp1perp * duvy.x;
    let b = dp2perp * duvx.y + dp1perp * duvy.y;
    let inv = inverseSqrt(max(max(dot(t, t), dot(b, b)), 1e-12));
    let tt = t * inv;
    let bb = b * inv;
    return normalize(n + (tt * tn.x + bb * tn.y) * strength);
}

fn layer(uv: vec2<f32>, i: i32, dx: vec2<f32>, dy: vec2<f32>) -> vec4<f32> {
    return textureSampleGrad(surf_tex, surf_smp, uv, i, dx, dy);
}

struct FOut {
    @location(0) color: vec4<f32>,
};

@fragment
fn fs_main(i: VOut, @builtin(front_facing) front: bool) -> FOut {
    let kind = i32(i.mat.x + 0.5);
    var n = normalize(i.normal);
    let dpx = dpdx(i.world);
    let dpy = dpdy(i.world);
    // Surface texture coordinates: uv in metres for the circuit (lateral, along), 4 m tiles; world XZ for grass
    let tuv = i.uv * 0.25;
    let tdx = dpdx(tuv);
    let tdy = dpdy(tuv);
    let wuv = i.world.xz * 0.25;
    let wdx = dpdx(wuv);
    let wdy = dpdy(wuv);

    // Every surface texture is sampled up front, in uniform control flow
    let asph_h = layer(tuv, 0, tdx, tdy).r;
    let asph_n = layer(tuv, 1, tdx, tdy);
    let grav_h = layer(tuv * 2.0, 2, tdx * 2.0, tdy * 2.0).r;
    let grav_n = layer(tuv * 2.0, 3, tdx * 2.0, tdy * 2.0);
    let grass_n = layer(wuv * 1.5, 4, wdx * 1.5, wdy * 1.5);
    let kerb_n = layer(tuv * 2.0, 7, tdx * 2.0, tdy * 2.0);

    var s: Surface;
    s.albedo = i.color;
    s.n = n;
    s.rough = i.mat.y;
    s.metal = i.mat.z;
    s.emissive = vec3<f32>(0.0);
    s.clearcoat = 0.0;
    s.translucency = 0.0;
    s.ao = 1.0;

    let dist = length(g.cam_pos.xyz - i.world);
    // Fine detail fades with distance (it would only shimmer)
    let detail = 1.0 - smoothstep(30.0, 160.0, dist);
    let macro_n = fbm(i.world.xz * 0.05);

    switch kind {
        case 1: {
            // Road asphalt. uv.x: metres right of the centreline, uv.y: distance; colour.x: half width, .y: racing line
            let half = i.color.x;
            let lat = i.uv.x;
            var alb = vec3<f32>(0.052, 0.054, 0.058) * (0.78 + 0.5 * asph_h) * (0.86 + 0.28 * macro_n);
            // The rubbered line, darker where the cars run
            let dl = (lat - i.color.y) / 1.1;
            alb *= 1.0 - 0.38 * exp(-dl * dl);
            var rough = 0.82 - 0.12 * exp(-dl * dl);
            // White edge lines
            let edge = half - abs(lat);
            if (edge > 0.0 && edge < 0.16) {
                alb = vec3<f32>(0.62, 0.62, 0.6);
                rough = 0.55;
            }
            s.albedo = alb;
            s.rough = rough;
            s.n = perturb(n, i.world, tuv, tdx, tdy, dpx, dpy, (asph_n.xy * 2.0 - 1.0), 0.55 * detail);
        }
        case 2: {
            s.albedo = vec3<f32>(0.42, 0.34, 0.23) * (0.6 + 0.65 * grav_h) * (0.85 + 0.3 * macro_n);
            s.rough = 0.95;
            s.n = perturb(n, i.world, tuv * 2.0, tdx * 2.0, tdy * 2.0, dpx, dpy, (grav_n.xy * 2.0 - 1.0), 0.9 * detail);
        }
        case 3: {
            // Grass: mowing stripes along the circuit (uv.y) and a patchy field
            let stripe = select(0.9, 1.1, fract(i.uv.y / 24.0) < 0.5);
            let patches = 0.7 + 0.6 * fbm(i.world.xz * 0.11) ;
            let fine = 0.85 + 0.3 * vnoise(i.world.xz * 2.7);
            var alb = vec3<f32>(0.062, 0.105, 0.03) * patches * fine;
            // Bands along the circuit carry colour.x = 1: mown stripes there, a plain field elsewhere
            alb *= select(1.0, stripe, i.color.x > 0.5);
            s.albedo = alb * vec3<f32>(1.0, 1.0, 0.9);
            s.rough = 0.92;
            s.n = perturb(n, i.world, wuv * 1.5, wdx * 1.5, wdy * 1.5, dpx, dpy, (grass_n.xy * 2.0 - 1.0), 0.8 * detail);
        }
        case 4: {
            // Kerb: 2 m stripes of the vertex colour and white
            let st = fract(i.uv.y / 4.0) < 0.5;
            s.albedo = select(vec3<f32>(0.68, 0.68, 0.66), i.color, st);
            s.rough = 0.55;
            s.n = perturb(n, i.world, tuv * 2.0, tdx * 2.0, tdy * 2.0, dpx, dpy, (kerb_n.xy * 2.0 - 1.0), 0.6 * detail);
        }
        case 5: {
            s.albedo = i.color * (0.75 + 0.45 * asph_h) * (0.9 + 0.2 * macro_n);
            s.rough = 0.8;
            s.n = perturb(n, i.world, tuv, tdx, tdy, dpx, dpy, (asph_n.xy * 2.0 - 1.0), 0.45 * detail);
        }
        case 6: {
            s.clearcoat = 1.0;
        }
        case 7: {
            s.emissive = i.color * i.mat.w * d.tint.a;
            s.albedo = i.color * 0.2;
        }
        case 8: {
            s.albedo = vec3<f32>(0.022, 0.022, 0.024);
            s.rough = 0.88;
        }
        case 9: {
            s.albedo = vec3<f32>(0.006, 0.007, 0.009);
            s.rough = 0.04;
            s.clearcoat = 1.0;
        }
        case 10: {
            // Carbon twill: a fine diagonal weave in the model's own space
            let p = i.local * 260.0;
            let w = step(0.5, fract((floor(p.x) + floor(p.y + p.z)) * 0.5));
            s.albedo = i.color * (0.8 + 0.4 * w * detail);
            s.clearcoat = 0.8;
        }
        case 11: {
            // The crowd: one colour per seat
            let cell = floor(i.world * vec3<f32>(3.4, 4.0, 3.4));
            let hsh = hash31(cell);
            let hue = vec3<f32>(hash31(cell + 7.0), hash31(cell + 13.0), hash31(cell + 29.0));
            // Mostly muted clothes, with a few team colours; gaps between people
            let grey = vec3<f32>(dot(hue, vec3<f32>(0.33)));
            let cloth = mix(grey, hue, 0.45 + 0.4 * step(0.8, hsh)) * 0.32;
            s.albedo = mix(vec3<f32>(0.03), cloth, step(0.18, hsh));
            s.rough = 0.9;
        }
        case 12: {
            let v = hash31(floor(i.world * 1.7));
            s.albedo = i.color * (0.7 + 0.5 * v);
            s.rough = 0.8;
            s.translucency = 0.6;
        }
        default: {}
    }

    // Thin and open geometry has no inside: light the side that faces the camera (track surfaces keep theirs)
    if (kind == 0 || kind >= 6) {
        let vdir = normalize(g.cam_pos.xyz - i.world);
        if (dot(s.n, vdir) < -0.2) {
            s.n = -s.n;
        }
    }
    let shadow = shadow_at(i.world, n);
    var col = light(s, i.world, shadow);
    col = apply_fog(col, i.world);
    var o: FOut;
    o.color = vec4<f32>(col, 1.0);
    return o;
}

// ---------------------------------------------------------------------------------------------------------------
// Shadow map (depth only)
// ---------------------------------------------------------------------------------------------------------------

@vertex
fn vs_shadow(v: VIn) -> @builtin(position) vec4<f32> {
    return g.light_vp * d.model * vec4<f32>(v.pos, 1.0);
}

// ---------------------------------------------------------------------------------------------------------------
// Sky (a full-screen triangle behind everything)
// ---------------------------------------------------------------------------------------------------------------

struct SkyOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) ndc: vec2<f32>,
};

@vertex
fn vs_fullscreen(@builtin(vertex_index) vi: u32) -> SkyOut {
    let x = f32((vi << 1u) & 2u) * 2.0 - 1.0;
    let y = f32(vi & 2u) * 2.0 - 1.0;
    var o: SkyOut;
    o.clip = vec4<f32>(x, y, 0.0, 1.0);
    o.ndc = vec2<f32>(x, y);
    return o;
}

@fragment
fn fs_sky(i: SkyOut) -> @location(0) vec4<f32> {
    let far = g.inv_view_proj * vec4<f32>(i.ndc, 0.0001, 1.0);
    let near = g.inv_view_proj * vec4<f32>(i.ndc, 1.0, 1.0);
    let dir = normalize(far.xyz / far.w - near.xyz / near.w);
    return vec4<f32>(sky_color(dir, true), 1.0);
}

// ---------------------------------------------------------------------------------------------------------------
// Post: exposure, GT7 tone mapping (gt7-curve.ts), vignette, sRGB encoding
// ---------------------------------------------------------------------------------------------------------------

@group(0) @binding(6) var hdr_tex: texture_2d<f32>;

const GT7_PEAK: f32 = 2.5;
const GT7_ALPHA: f32 = 0.25;
const GT7_MID: f32 = 0.538;
const GT7_LINEAR: f32 = 0.444;
const GT7_TOE: f32 = 1.28;
const GT7_BLEND: f32 = 0.6;
const GT7_FADE_START: f32 = 0.98;
const GT7_FADE_END: f32 = 1.16;
const GT7_INPUT: f32 = 1.75;

fn gt7_curve(x: f32) -> f32 {
    let k = (GT7_LINEAR - 1.0) / (GT7_ALPHA - 1.0);
    let ka = GT7_PEAK * GT7_LINEAR + GT7_PEAK * k;
    let kb = -GT7_PEAK * k * exp(GT7_LINEAR / k);
    let kc = -1.0 / (k * GT7_PEAK);
    if (x <= 0.0) {
        return 0.0;
    }
    if (x < GT7_LINEAR * GT7_PEAK) {
        let w = smoothstep(0.0, GT7_MID, x);
        let toe = GT7_MID * pow(x / GT7_MID, GT7_TOE);
        return (1.0 - w) * toe + w * x;
    }
    return ka + kb * exp(x * kc);
}

fn pq_encode(fb: f32) -> f32 {
    let y = max(fb, 0.0) * (100.0 / 10000.0);
    let m1 = 2610.0 / 16384.0;
    let m2 = (2523.0 / 4096.0) * 128.0;
    let c1 = 3424.0 / 4096.0;
    let c2 = (2413.0 / 4096.0) * 32.0;
    let c3 = (2392.0 / 4096.0) * 32.0;
    let ym = pow(y, m1);
    return pow((c1 + c2 * ym) / (1.0 + c3 * ym), m2);
}

fn pq_decode(n: f32) -> f32 {
    let m1 = 2610.0 / 16384.0;
    let m2 = (2523.0 / 4096.0) * 128.0;
    let c1 = 3424.0 / 4096.0;
    let c2 = (2413.0 / 4096.0) * 32.0;
    let c3 = (2392.0 / 4096.0) * 32.0;
    if (n <= 0.0) {
        return 0.0;
    }
    let nm = pow(n, 1.0 / m2);
    let num = max(nm - c1, 0.0);
    let den = max(c2 - c3 * nm, 1e-7);
    return pow(num / den, 1.0 / m1) * 100.0;
}

fn to_ictcp(c: vec3<f32>) -> vec3<f32> {
    let lms = vec3<f32>(
        dot(vec3<f32>(1688.0, 2146.0, 262.0) / 4096.0, c),
        dot(vec3<f32>(683.0, 2951.0, 462.0) / 4096.0, c),
        dot(vec3<f32>(99.0, 309.0, 3688.0) / 4096.0, c));
    let p = vec3<f32>(pq_encode(lms.x), pq_encode(lms.y), pq_encode(lms.z));
    return vec3<f32>(
        dot(vec3<f32>(0.5, 0.5, 0.0), p),
        dot(vec3<f32>(6610.0, -13613.0, 7003.0) / 4096.0, p),
        dot(vec3<f32>(17933.0, -17390.0, -543.0) / 4096.0, p));
}

fn from_ictcp(c: vec3<f32>) -> vec3<f32> {
    let p = vec3<f32>(
        dot(vec3<f32>(1.0, 0.00860903703793281, 0.11102962500302593), c),
        dot(vec3<f32>(1.0, -0.00860903703793281, -0.11102962500302593), c),
        dot(vec3<f32>(1.0, 0.56003133571067909, -0.3206271749873188), c));
    let lms = vec3<f32>(pq_decode(p.x), pq_decode(p.y), pq_decode(p.z));
    return vec3<f32>(
        dot(vec3<f32>(3.4366066943330793, -2.5064521186562705, 0.0698454243231915), lms),
        dot(vec3<f32>(-0.7913295555989289, 1.9836004517922909, -0.192270896193362), lms),
        dot(vec3<f32>(-0.0259498996905927, -0.0989137147117265, 1.1248636144023192), lms));
}

fn gt7(c709: vec3<f32>) -> vec3<f32> {
    let c = max(c709, vec3<f32>(0.0)) * GT7_INPUT;
    let c20 = vec3<f32>(
        dot(vec3<f32>(0.627404, 0.329282, 0.0433136), c),
        dot(vec3<f32>(0.069097, 0.91954, 0.0113612), c),
        dot(vec3<f32>(0.0163916, 0.0880132, 0.895595), c));
    let ucs = to_ictcp(c20);
    let sk = vec3<f32>(gt7_curve(c20.x), gt7_curve(c20.y), gt7_curve(c20.z));
    let sk_ucs = to_ictcp(sk);
    let target_ucs = to_ictcp(vec3<f32>(GT7_PEAK)).x;
    let chroma = 1.0 - smoothstep(GT7_FADE_START, GT7_FADE_END, ucs.x / target_ucs);
    let sc = from_ictcp(vec3<f32>(sk_ucs.x, ucs.y * chroma, ucs.z * chroma));
    let o20 = min(vec3<f32>(GT7_PEAK), (1.0 - GT7_BLEND) * sk + GT7_BLEND * sc) / GT7_PEAK;
    let o = vec3<f32>(
        dot(vec3<f32>(1.660491, -0.5876411, -0.0728499), o20),
        dot(vec3<f32>(-0.1245505, 1.1328999, -0.0083494), o20),
        dot(vec3<f32>(-0.0181508, -0.1005789, 1.1187297), o20));
    return clamp(o, vec3<f32>(0.0), vec3<f32>(1.0));
}

fn srgb_encode(c: vec3<f32>) -> vec3<f32> {
    let lo = c * 12.92;
    let hi = 1.055 * pow(c, vec3<f32>(1.0 / 2.4)) - 0.055;
    return select(hi, lo, c <= vec3<f32>(0.0031308));
}

@fragment
fn fs_post(i: SkyOut) -> @location(0) vec4<f32> {
    let dims = vec2<f32>(textureDimensions(hdr_tex));
    let uv = vec2<f32>(i.ndc.x * 0.5 + 0.5, 0.5 - i.ndc.y * 0.5);
    let px = vec2<i32>(clamp(uv * dims, vec2<f32>(0.0), dims - 1.0));
    var c = textureLoad(hdr_tex, px, 0).rgb;
    // A soft bloom from the brightest neighbours (the sun, lamps)
    var glow = vec3<f32>(0.0);
    for (var k = 1; k <= 4; k++) {
        let o = k * 3;
        let a = textureLoad(hdr_tex, clamp(px + vec2<i32>(o, 0), vec2<i32>(0), vec2<i32>(dims) - 1), 0).rgb;
        let b = textureLoad(hdr_tex, clamp(px - vec2<i32>(o, 0), vec2<i32>(0), vec2<i32>(dims) - 1), 0).rgb;
        let e = textureLoad(hdr_tex, clamp(px + vec2<i32>(0, o), vec2<i32>(0), vec2<i32>(dims) - 1), 0).rgb;
        let f = textureLoad(hdr_tex, clamp(px - vec2<i32>(0, o), vec2<i32>(0), vec2<i32>(dims) - 1), 0).rgb;
        glow += (max(a - 1.1, vec3<f32>(0.0)) + max(b - 1.1, vec3<f32>(0.0)) + max(e - 1.1, vec3<f32>(0.0)) + max(f - 1.1, vec3<f32>(0.0))) / f32(k);
    }
    c += glow * 0.035;
    c *= g.params.y;
    var o = gt7(c);
    // Vignette
    let r = length(i.ndc * vec2<f32>(1.0, 0.8));
    o *= 1.0 - g.params2.z * smoothstep(0.55, 1.45, r);
    var e = srgb_encode(o);
    // Dither against banding in the sky
    e += (hash21(uv * dims + fract(g.params.z)) - 0.5) / 255.0;
    // gpui takes BGRA bytes: the target is Bgra8Unorm, so this is written as RGBA and stored swizzled
    return vec4<f32>(e, 1.0);
}

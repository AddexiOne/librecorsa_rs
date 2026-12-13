//! LibreCorsa's 3D view, the counterpart of the web game's three.js scene: the circuit, the cars, the sky and the
//! cockpit, drawn off screen with wgpu (the WebGPU API, natively on Vulkan, Metal, DX12 or GL) and read back as
//! BGRA bytes for the UI to show under its HUD.
//!
//! The renderer owns its own GPU device: gpui draws its window through wgpu too, but has no way to host another
//! surface on Linux, so the frame goes through memory. One frame:
//!
//! 1. the sun's shadow map, an orthographic depth pass around the camera;
//! 2. the scene into a 4x multisampled HDR target: sky first, then every mesh lit by the sun, the sky and the fill,
//!    with fog;
//! 3. the post pass: exposure and the GT7 tone curve the game uses, a little bloom and vignette, sRGB;
//! 4. a copy into a mapped buffer.

pub mod car;
pub mod from_core;
mod digits;
pub mod mesh;
pub mod track;

use anyhow::{anyhow, Context, Result};
use bytemuck::{Pod, Zeroable};
use car::{CarLook, CarModel};
use glam::{Mat4, Vec3, Vec4};
use mesh::{srgb, Builder, Mat, MeshData, Vertex};
use std::collections::HashMap;
use std::rc::Rc;
use wgpu::util::DeviceExt;

pub use car::Style;
pub use glam;

/// One wheel as the physics has it
#[derive(Clone, Copy, Debug, Default)]
pub struct WheelPose {
    /// Ahead of the centre of mass (m)
    pub px: f32,
    /// Right of it (m)
    pub py: f32,
    /// Road-wheel angle (rad, + right)
    pub steer: f32,
    /// Rolling angle (rad)
    pub spin: f32,
    /// Up from its static place (m): suspension travel
    pub lift: f32,
}

/// A car to draw this frame
#[derive(Clone, Debug)]
pub struct CarPose {
    pub look: CarLook,
    /// World position of its centre of mass on the road (x, height, z)
    pub pos: Vec3,
    /// Heading (rad, 0 = +x, increasing to the right)
    pub heading: f32,
    pub pitch: f32,
    pub roll: f32,
    pub wheels: [WheelPose; 4],
    /// Steering input -1..1 (the steering wheel turns 1.45 rad either way)
    pub steer_input: f32,
    pub brake: f32,
    /// Engine speed as a share of the limiter, for the shift lights
    pub rpm_frac: f32,
    pub gear: i32,
    pub speed_kmh: f32,
    /// Rear flap open (DRS / X-mode), 0..1
    pub flap_open: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Onboard {
    /// The driver's view, over the steering wheel
    Cockpit,
    /// On the roll hoop
    TCam,
}

#[derive(Clone, Copy, Debug)]
pub enum Camera3d {
    /// Fixed to a car; `head` moves the eye in the chassis' axes (head motion under load)
    Onboard { car: usize, mount: Onboard, head: Vec3, look_yaw: f32 },
    /// Behind a car, along `yaw` (a lagged heading), `dist` back and `height` up
    Chase { car: usize, yaw: f32, dist: f32, height: f32 },
    Free { eye: Vec3, target: Vec3, fov_deg: f32 },
}

pub struct Scene3d<'a> {
    pub cars: &'a [CarPose],
    pub camera: Camera3d,
    /// Start lights lit, 0..5
    pub lights: u32,
    /// Seconds, for the clouds' drift
    pub time: f32,
}

/// The golden-hour look (golden-hour-environment.ts)
#[derive(Clone, Copy, Debug)]
pub struct Lighting {
    pub sun_elevation_deg: f32,
    pub sun_azimuth_deg: f32,
    pub sun_color: Vec3,
    pub sun_intensity: f32,
    pub sky_zenith: Vec3,
    pub sky_horizon: Vec3,
    pub fill_sky: Vec3,
    pub fill_ground: Vec3,
    pub fill_intensity: f32,
    pub fog_density: f32,
    pub exposure: f32,
    pub cloud: f32,
    pub env_intensity: f32,
}

impl Default for Lighting {
    fn default() -> Self {
        Lighting {
            sun_elevation_deg: 14.0,
            sun_azimuth_deg: 127.0,
            sun_color: srgb(0xffebd6),
            sun_intensity: 5.0,
            sky_zenith: srgb(0x5a8fd8),
            sky_horizon: srgb(0xe8c6a0),
            fill_sky: srgb(0xc4d8ee),
            fill_ground: srgb(0x6b6a3a),
            fill_intensity: 0.13,
            fog_density: 0.00035,
            exposure: 1.15,
            cloud: 0.25,
            env_intensity: 1.0,
        }
    }
}

impl Lighting {
    /// Towards the sun, in the three.js Sky convention (azimuth 0 = +Z, 90 = +X)
    pub fn sun_dir(&self) -> Vec3 {
        let el = self.sun_elevation_deg.to_radians();
        let az = self.sun_azimuth_deg.to_radians();
        Vec3::new(el.cos() * az.sin(), el.sin(), el.cos() * az.cos()).normalize()
    }
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct Globals {
    view_proj: [[f32; 4]; 4],
    inv_view_proj: [[f32; 4]; 4],
    light_vp: [[f32; 4]; 4],
    cam_pos: [f32; 4],
    sun_dir: [f32; 4],
    sun_color: [f32; 4],
    sky_zenith: [f32; 4],
    sky_horizon: [f32; 4],
    fill_sky: [f32; 4],
    fill_ground: [f32; 4],
    params: [f32; 4],
    params2: [f32; 4],
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct DrawU {
    model: [[f32; 4]; 4],
    tint: [f32; 4],
    extra: [f32; 4],
}

const DRAW_STRIDE: u64 = 256;
const HDR: wgpu::TextureFormat = wgpu::TextureFormat::Rgba16Float;
const DEPTH: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
const OUT: wgpu::TextureFormat = wgpu::TextureFormat::Bgra8Unorm;
const SHADOW_SIZE: u32 = 2048;

struct GpuMesh {
    vbuf: wgpu::Buffer,
    ibuf: wgpu::Buffer,
    count: u32,
}

struct GpuCar {
    model: CarModel,
    body: Rc<GpuMesh>,
    glass: Option<Rc<GpuMesh>>,
    driver: Rc<GpuMesh>,
    wheel_front: Rc<GpuMesh>,
    wheel_rear: Rc<GpuMesh>,
    steering: Rc<GpuMesh>,
    brake_lights: Rc<GpuMesh>,
    flap: Option<Rc<GpuMesh>>,
    last_used: u64,
}

struct Targets {
    width: u32,
    height: u32,
    hdr_msaa: Option<wgpu::TextureView>,
    depth: wgpu::TextureView,
    hdr: wgpu::TextureView,
    out: wgpu::Texture,
    out_view: wgpu::TextureView,
    readback: wgpu::Buffer,
    padded_row: u32,
    post_bg: wgpu::BindGroup,
}

struct TrackGpu {
    id: String,
    ground: Rc<GpuMesh>,
    scenery: Rc<GpuMesh>,
    lamp: Rc<GpuMesh>,
    lamps: Vec<Mat4>,
}

struct DrawItem {
    mesh: Rc<GpuMesh>,
    model: Mat4,
    tint: Vec4,
    shadow: bool,
}

pub struct Renderer {
    device: wgpu::Device,
    queue: wgpu::Queue,
    pub adapter_name: String,
    samples: u32,
    globals: wgpu::Buffer,
    draws: wgpu::Buffer,
    draw_capacity: u64,
    g1_layout: wgpu::BindGroupLayout,
    post_layout: wgpu::BindGroupLayout,
    g0: wgpu::BindGroup,
    g0_shadow: wgpu::BindGroup,
    g1: wgpu::BindGroup,
    main_pipe: wgpu::RenderPipeline,
    sky_pipe: wgpu::RenderPipeline,
    shadow_pipe: wgpu::RenderPipeline,
    post_pipe: wgpu::RenderPipeline,
    shadow_view: wgpu::TextureView,
    targets: Option<Targets>,
    track: Option<TrackGpu>,
    cars: HashMap<String, GpuCar>,
    frame: u64,
    pub lighting: Lighting,
    /// Shadows on (the sun's shadow map)
    pub shadows: bool,
}

impl Renderer {
    pub fn new() -> Result<Self> {
        let mut desc = wgpu::InstanceDescriptor::new_without_display_handle_from_env();
        if std::env::var("WGPU_BACKEND").is_err() {
            desc.backends = wgpu::Backends::VULKAN | wgpu::Backends::METAL | wgpu::Backends::DX12 | wgpu::Backends::GL;
        }
        let instance = wgpu::Instance::new(desc);
        let adapter = pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            force_fallback_adapter: false,
            compatible_surface: None,
            apply_limit_buckets: false,
        }))
        .context("no GPU adapter for the 3D view")?;
        let info = adapter.get_info();
        let limits = wgpu::Limits::downlevel_defaults().using_resolution(adapter.limits());
        let (device, queue) = pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor {
            label: Some("librecorsa-3d"),
            required_features: wgpu::Features::empty(),
            required_limits: limits,
            memory_hints: wgpu::MemoryHints::Performance,
            trace: wgpu::Trace::Off,
            experimental_features: wgpu::ExperimentalFeatures::disabled(),
            default_queue: wgpu::QueueDescriptor::default(),
        }))
        .context("could not open the GPU device")?;

        let hdr_flags = adapter.get_texture_format_features(HDR).flags;
        let samples = if hdr_flags.sample_count_supported(4) && hdr_flags.contains(wgpu::TextureFormatFeatureFlags::MULTISAMPLE_RESOLVE) {
            4
        } else {
            1
        };
        let samples = std::env::var("LIBRECORSA_MSAA").ok().and_then(|v| v.parse().ok()).filter(|&s: &u32| s == 1 || s == 4).map(|s| s.min(samples)).unwrap_or(samples);

        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("librecorsa-3d"),
            source: wgpu::ShaderSource::Wgsl(include_str!("shader.wgsl").into()),
        });

        let uniform_entry = |binding: u32, vis: wgpu::ShaderStages, dynamic: bool| wgpu::BindGroupLayoutEntry {
            binding,
            visibility: vis,
            ty: wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: dynamic, min_binding_size: None },
            count: None,
        };
        let vf = wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT;
        let g0_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("g0"),
            entries: &[
                uniform_entry(0, vf, false),
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture { sample_type: wgpu::TextureSampleType::Float { filterable: true }, view_dimension: wgpu::TextureViewDimension::D2Array, multisampled: false },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry { binding: 2, visibility: wgpu::ShaderStages::FRAGMENT, ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering), count: None },
                wgpu::BindGroupLayoutEntry {
                    binding: 3,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture { sample_type: wgpu::TextureSampleType::Depth, view_dimension: wgpu::TextureViewDimension::D2, multisampled: false },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry { binding: 4, visibility: wgpu::ShaderStages::FRAGMENT, ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Comparison), count: None },
            ],
        });
        let shadow_g0_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: Some("g0-shadow"), entries: &[uniform_entry(0, vf, false)] });
        let g1_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: Some("g1"), entries: &[uniform_entry(0, vf, true)] });
        let post_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("post"),
            entries: &[
                uniform_entry(0, vf, false),
                wgpu::BindGroupLayoutEntry {
                    binding: 6,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture { sample_type: wgpu::TextureSampleType::Float { filterable: false }, view_dimension: wgpu::TextureViewDimension::D2, multisampled: false },
                    count: None,
                },
            ],
        });

        let globals = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("globals"),
            size: std::mem::size_of::<Globals>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let draw_capacity = 1024;
        let draws = Self::make_draw_buffer(&device, draw_capacity);

        // Surface textures, as the game's public/surface set
        let surf_view = surface_textures(&device, &queue)?;
        let surf_smp = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("surface"),
            address_mode_u: wgpu::AddressMode::Repeat,
            address_mode_v: wgpu::AddressMode::Repeat,
            address_mode_w: wgpu::AddressMode::Repeat,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            mipmap_filter: wgpu::MipmapFilterMode::Linear,
            anisotropy_clamp: 8,
            ..Default::default()
        });
        let shadow_tex = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("shadow"),
            size: wgpu::Extent3d { width: SHADOW_SIZE, height: SHADOW_SIZE, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: DEPTH,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
            view_formats: &[],
            texture_binding_view_dimension: None,
        });
        let shadow_view = shadow_tex.create_view(&Default::default());
        let shadow_smp = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("shadow"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            compare: Some(wgpu::CompareFunction::LessEqual),
            ..Default::default()
        });
        let g0 = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("g0"),
            layout: &g0_layout,
            entries: &[
                wgpu::BindGroupEntry { binding: 0, resource: globals.as_entire_binding() },
                wgpu::BindGroupEntry { binding: 1, resource: wgpu::BindingResource::TextureView(&surf_view) },
                wgpu::BindGroupEntry { binding: 2, resource: wgpu::BindingResource::Sampler(&surf_smp) },
                wgpu::BindGroupEntry { binding: 3, resource: wgpu::BindingResource::TextureView(&shadow_view) },
                wgpu::BindGroupEntry { binding: 4, resource: wgpu::BindingResource::Sampler(&shadow_smp) },
            ],
        });
        let g0_shadow = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("g0-shadow"),
            layout: &shadow_g0_layout,
            entries: &[wgpu::BindGroupEntry { binding: 0, resource: globals.as_entire_binding() }],
        });
        let g1 = Self::make_g1(&device, &g1_layout, &draws);

        let vlayout = wgpu::VertexBufferLayout {
            array_stride: std::mem::size_of::<Vertex>() as u64,
            step_mode: wgpu::VertexStepMode::Vertex,
            attributes: &Vertex::ATTRIBS,
        };
        let main_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: Some("main"), bind_group_layouts: &[Some(&g0_layout), Some(&g1_layout)], immediate_size: 0 });
        let prim = wgpu::PrimitiveState { topology: wgpu::PrimitiveTopology::TriangleList, cull_mode: None, ..Default::default() };
        let ms = wgpu::MultisampleState { count: samples, mask: !0, alpha_to_coverage_enabled: false };
        let main_pipe = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("main"),
            layout: Some(&main_layout),
            vertex: wgpu::VertexState { module: &shader, entry_point: Some("vs_main"), buffers: &[Some(vlayout.clone())], compilation_options: Default::default() },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_main"),
                targets: &[Some(wgpu::ColorTargetState { format: HDR, blend: None, write_mask: wgpu::ColorWrites::ALL })],
                compilation_options: Default::default(),
            }),
            primitive: prim,
            depth_stencil: Some(wgpu::DepthStencilState {
                format: DEPTH,
                depth_write_enabled: Some(true),
                depth_compare: Some(wgpu::CompareFunction::Greater),
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: ms,
            multiview_mask: None,
            cache: None,
        });
        let sky_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: Some("sky"), bind_group_layouts: &[Some(&g0_layout)], immediate_size: 0 });
        let sky_pipe = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("sky"),
            layout: Some(&sky_layout),
            vertex: wgpu::VertexState { module: &shader, entry_point: Some("vs_fullscreen"), buffers: &[], compilation_options: Default::default() },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_sky"),
                targets: &[Some(wgpu::ColorTargetState { format: HDR, blend: None, write_mask: wgpu::ColorWrites::ALL })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: Some(wgpu::DepthStencilState {
                format: DEPTH,
                depth_write_enabled: Some(false),
                depth_compare: Some(wgpu::CompareFunction::Always),
                stencil: Default::default(),
                bias: Default::default(),
            }),
            multisample: ms,
            multiview_mask: None,
            cache: None,
        });
        let shadow_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: Some("shadow"), bind_group_layouts: &[Some(&shadow_g0_layout), Some(&g1_layout)], immediate_size: 0 });
        let shadow_pipe = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("shadow"),
            layout: Some(&shadow_layout),
            vertex: wgpu::VertexState { module: &shader, entry_point: Some("vs_shadow"), buffers: &[Some(vlayout)], compilation_options: Default::default() },
            fragment: None,
            primitive: prim,
            depth_stencil: Some(wgpu::DepthStencilState {
                format: DEPTH,
                depth_write_enabled: Some(true),
                depth_compare: Some(wgpu::CompareFunction::LessEqual),
                stencil: Default::default(),
                bias: wgpu::DepthBiasState { constant: 2, slope_scale: 2.0, clamp: 0.0 },
            }),
            multisample: Default::default(),
            multiview_mask: None,
            cache: None,
        });
        let post_pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: Some("post"), bind_group_layouts: &[Some(&post_layout)], immediate_size: 0 });
        let post_pipe = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("post"),
            layout: Some(&post_pl),
            vertex: wgpu::VertexState { module: &shader, entry_point: Some("vs_fullscreen"), buffers: &[], compilation_options: Default::default() },
            fragment: Some(wgpu::FragmentState {
                module: &shader,
                entry_point: Some("fs_post"),
                targets: &[Some(wgpu::ColorTargetState { format: OUT, blend: None, write_mask: wgpu::ColorWrites::ALL })],
                compilation_options: Default::default(),
            }),
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: None,
            multisample: Default::default(),
            multiview_mask: None,
            cache: None,
        });

        Ok(Renderer {
            device,
            queue,
            adapter_name: format!("{} ({:?})", info.name, info.backend),
            samples,
            globals,
            draws,
            draw_capacity,
            g1_layout,
            post_layout,
            g0,
            g0_shadow,
            g1,
            main_pipe,
            sky_pipe,
            shadow_pipe,
            post_pipe,
            shadow_view,
            targets: None,
            track: None,
            cars: HashMap::new(),
            frame: 0,
            lighting: Lighting::default(),
            shadows: true,
        })
    }

    fn make_draw_buffer(device: &wgpu::Device, capacity: u64) -> wgpu::Buffer {
        device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("draws"),
            size: capacity * DRAW_STRIDE,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        })
    }

    fn make_g1(device: &wgpu::Device, layout: &wgpu::BindGroupLayout, draws: &wgpu::Buffer) -> wgpu::BindGroup {
        device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("g1"),
            layout,
            entries: &[wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding { buffer: draws, offset: 0, size: wgpu::BufferSize::new(std::mem::size_of::<DrawU>() as u64) }),
            }],
        })
    }

    pub fn samples(&self) -> u32 {
        self.samples
    }

    fn upload(&self, m: &MeshData) -> Option<Rc<GpuMesh>> {
        if m.idx.is_empty() {
            return None;
        }
        let vbuf = self.device.create_buffer_init(&wgpu::util::BufferInitDescriptor { label: None, contents: bytemuck::cast_slice(&m.verts), usage: wgpu::BufferUsages::VERTEX });
        let ibuf = self.device.create_buffer_init(&wgpu::util::BufferInitDescriptor { label: None, contents: bytemuck::cast_slice(&m.idx), usage: wgpu::BufferUsages::INDEX });
        Some(Rc::new(GpuMesh { vbuf, ibuf, count: m.idx.len() as u32 }))
    }

    /// Builds the circuit's meshes (once per circuit)
    pub fn set_track(&mut self, track: &librecorsa_core::track::Track) {
        if self.track.as_ref().is_some_and(|t| t.id == track.id) {
            return;
        }
        let scene = track::build(track);
        let empty = || MeshData { verts: vec![Vertex { pos: [0.0; 3], normal: [0.0, 1.0, 0.0], uv: [0.0; 2], color: [0.0; 3], mat: [0.0; 4] }; 3], idx: vec![0, 1, 2] };
        let up = |m: &MeshData| self.upload(m).unwrap_or_else(|| self.upload(&empty()).expect("non-empty"));
        self.track = Some(TrackGpu { id: track.id.clone(), ground: up(&scene.ground), scenery: up(&scene.scenery), lamp: up(&scene.lamp), lamps: scene.lamps });
    }

    fn car(&mut self, look: &CarLook) -> &GpuCar {
        let key = look.key();
        if !self.cars.contains_key(&key) {
            let model = car::build(look);
            let need = |m: &MeshData| self.upload(m).expect("car mesh");
            let gc = GpuCar {
                body: need(&model.body),
                glass: self.upload(&model.glass),
                driver: need(&model.driver),
                wheel_front: need(&model.wheel_front),
                wheel_rear: need(&model.wheel_rear),
                steering: need(&model.steering),
                brake_lights: need(&model.brake_lights),
                flap: self.upload(&model.flap),
                model,
                last_used: self.frame,
            };
            // Forget models not drawn for a while (a pit stop changes the compound's colour, for one)
            if self.cars.len() > 64 {
                let frame = self.frame;
                self.cars.retain(|_, c| frame - c.last_used < 600);
            }
            self.cars.insert(key.clone(), gc);
        }
        let c = self.cars.get_mut(&key).expect("just inserted");
        c.last_used = self.frame;
        c
    }

    fn ensure_targets(&mut self, width: u32, height: u32) {
        if self.targets.as_ref().is_some_and(|t| t.width == width && t.height == height) {
            return;
        }
        let d = &self.device;
        let size = wgpu::Extent3d { width, height, depth_or_array_layers: 1 };
        let tex = |label: &str, format: wgpu::TextureFormat, samples: u32, usage: wgpu::TextureUsages| {
            d.create_texture(&wgpu::TextureDescriptor { label: Some(label), size, mip_level_count: 1, sample_count: samples, dimension: wgpu::TextureDimension::D2, format, usage, view_formats: &[], texture_binding_view_dimension: None })
        };
        let hdr_msaa = (self.samples > 1).then(|| tex("hdr-msaa", HDR, self.samples, wgpu::TextureUsages::RENDER_ATTACHMENT).create_view(&Default::default()));
        let depth = tex("depth", DEPTH, self.samples, wgpu::TextureUsages::RENDER_ATTACHMENT).create_view(&Default::default());
        let hdr = tex("hdr", HDR, 1, wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING).create_view(&Default::default());
        let out = tex("out", OUT, 1, wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC);
        let out_view = out.create_view(&Default::default());
        let padded_row = (width * 4).div_ceil(256) * 256;
        let readback = d.create_buffer(&wgpu::BufferDescriptor {
            label: Some("readback"),
            size: padded_row as u64 * height as u64,
            usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let post_bg = d.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("post"),
            layout: &self.post_layout,
            entries: &[wgpu::BindGroupEntry { binding: 0, resource: self.globals.as_entire_binding() }, wgpu::BindGroupEntry { binding: 6, resource: wgpu::BindingResource::TextureView(&hdr) }],
        });
        self.targets = Some(Targets { width, height, hdr_msaa, depth, hdr, out, out_view, readback, padded_row, post_bg });
    }

    /// The model matrix of a car: chassis axes (+X left, +Y up, +Z forward) onto the world, with pitch and roll
    pub fn car_matrix(p: &CarPose) -> Mat4 {
        let f = Vec3::new(p.heading.cos(), 0.0, p.heading.sin());
        let r = Vec3::new(-f.z, 0.0, f.x);
        let basis = Mat4::from_cols((-r).extend(0.0), Vec3::Y.extend(0.0), f.extend(0.0), p.pos.extend(1.0));
        basis * Mat4::from_rotation_x(-p.pitch) * Mat4::from_rotation_z(p.roll)
    }

    /// Renders a frame and returns it as BGRA bytes, `width` × `height`
    pub fn render(&mut self, scene: &Scene3d, width: u32, height: u32) -> Result<Vec<u8>> {
        let width = width.clamp(16, 4096);
        let height = height.clamp(16, 4096);
        self.frame += 1;
        self.ensure_targets(width, height);
        let aspect = width as f32 / height as f32;

        // Camera
        let (eye, target, up, fov, inside) = self.camera(scene);
        let view = Mat4::look_at_rh(eye, target, up);
        let near = if inside.is_some() { 0.03 } else { 0.1 };
        let proj = Mat4::perspective_infinite_reverse_rh(fov.to_radians(), aspect, near);
        let vp = proj * view;

        // Sun's shadow: an orthographic box ahead of the camera, snapped to its texels
        let lt = self.lighting;
        let sun = lt.sun_dir();
        let fwd = (target - eye).normalize_or_zero();
        let flat = Vec3::new(fwd.x, 0.0, fwd.z).normalize_or_zero();
        let reach = if inside.is_some() { 34.0 } else { 48.0 };
        let focus = eye + flat * (reach * 0.55);
        let light_view = Mat4::look_at_rh(focus + sun * 300.0, focus, Vec3::Y);
        let texel = 2.0 * reach / SHADOW_SIZE as f32;
        let fl = light_view.transform_point3(focus);
        let snap = Vec3::new((fl.x / texel).round() * texel - fl.x, (fl.y / texel).round() * texel - fl.y, 0.0);
        let light_view = Mat4::from_translation(snap) * light_view;
        let light_proj = Mat4::orthographic_rh(-reach, reach, -reach, reach, 1.0, 700.0);
        let light_vp = light_proj * light_view;

        let globals = Globals {
            view_proj: vp.to_cols_array_2d(),
            inv_view_proj: vp.inverse().to_cols_array_2d(),
            light_vp: light_vp.to_cols_array_2d(),
            cam_pos: eye.extend(1.0).to_array(),
            sun_dir: sun.extend(lt.sun_intensity).to_array(),
            sun_color: lt.sun_color.extend(1.0).to_array(),
            sky_zenith: lt.sky_zenith.extend(1.0).to_array(),
            sky_horizon: lt.sky_horizon.extend(1.0).to_array(),
            fill_sky: lt.fill_sky.extend(lt.fill_intensity).to_array(),
            fill_ground: lt.fill_ground.extend(1.0).to_array(),
            params: [lt.fog_density, lt.exposure, scene.time, if self.shadows { 0.85 } else { 0.0 }],
            params2: [lt.cloud, 0.0, if inside == Some(Onboard::Cockpit) { 0.32 } else { 0.22 }, lt.env_intensity],
        };
        self.queue.write_buffer(&self.globals, 0, bytemuck::bytes_of(&globals));

        // What to draw
        let items = self.collect(scene, inside)?;
        if items.len() as u64 > self.draw_capacity {
            self.draw_capacity = (items.len() as u64).next_power_of_two();
            self.draws = Self::make_draw_buffer(&self.device, self.draw_capacity);
            self.g1 = Self::make_g1(&self.device, &self.g1_layout, &self.draws);
        }
        let mut bytes = vec![0u8; items.len() * DRAW_STRIDE as usize];
        for (k, it) in items.iter().enumerate() {
            let u = DrawU { model: it.model.to_cols_array_2d(), tint: it.tint.to_array(), extra: [0.0; 4] };
            let o = k * DRAW_STRIDE as usize;
            bytes[o..o + std::mem::size_of::<DrawU>()].copy_from_slice(bytemuck::bytes_of(&u));
        }
        if !bytes.is_empty() {
            self.queue.write_buffer(&self.draws, 0, &bytes);
        }

        let t = self.targets.as_ref().expect("targets");
        let mut enc = self.device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("frame") });
        {
            let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("shadow"),
                color_attachments: &[],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &self.shadow_view,
                    depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Clear(1.0), store: wgpu::StoreOp::Store }),
                    stencil_ops: None,
                }),
                ..Default::default()
            });
            if self.shadows {
                pass.set_pipeline(&self.shadow_pipe);
                pass.set_bind_group(0, &self.g0_shadow, &[]);
                for (k, it) in items.iter().enumerate() {
                    if !it.shadow {
                        continue;
                    }
                    pass.set_bind_group(1, &self.g1, &[(k as u64 * DRAW_STRIDE) as u32]);
                    pass.set_vertex_buffer(0, it.mesh.vbuf.slice(..));
                    pass.set_index_buffer(it.mesh.ibuf.slice(..), wgpu::IndexFormat::Uint32);
                    pass.draw_indexed(0..it.mesh.count, 0, 0..1);
                }
            }
        }
        {
            let (view, resolve) = match &t.hdr_msaa {
                Some(ms) => (ms, Some(&t.hdr)),
                None => (&t.hdr, None),
            };
            let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("scene"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view,
                    resolve_target: resolve,
                    ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color::BLACK), store: wgpu::StoreOp::Store },
                    depth_slice: None,
                })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                    view: &t.depth,
                    depth_ops: Some(wgpu::Operations { load: wgpu::LoadOp::Clear(0.0), store: wgpu::StoreOp::Discard }),
                    stencil_ops: None,
                }),
                ..Default::default()
            });
            pass.set_pipeline(&self.sky_pipe);
            pass.set_bind_group(0, &self.g0, &[]);
            pass.draw(0..3, 0..1);
            pass.set_pipeline(&self.main_pipe);
            pass.set_bind_group(0, &self.g0, &[]);
            for (k, it) in items.iter().enumerate() {
                pass.set_bind_group(1, &self.g1, &[(k as u64 * DRAW_STRIDE) as u32]);
                pass.set_vertex_buffer(0, it.mesh.vbuf.slice(..));
                pass.set_index_buffer(it.mesh.ibuf.slice(..), wgpu::IndexFormat::Uint32);
                pass.draw_indexed(0..it.mesh.count, 0, 0..1);
            }
        }
        {
            let mut pass = enc.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("post"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &t.out_view,
                    resolve_target: None,
                    ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color::BLACK), store: wgpu::StoreOp::Store },
                    depth_slice: None,
                })],
                depth_stencil_attachment: None,
                ..Default::default()
            });
            pass.set_pipeline(&self.post_pipe);
            pass.set_bind_group(0, &t.post_bg, &[]);
            pass.draw(0..3, 0..1);
        }
        enc.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo { texture: &t.out, mip_level: 0, origin: wgpu::Origin3d::ZERO, aspect: wgpu::TextureAspect::All },
            wgpu::TexelCopyBufferInfo { buffer: &t.readback, layout: wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(t.padded_row), rows_per_image: Some(height) } },
            wgpu::Extent3d { width, height, depth_or_array_layers: 1 },
        );
        let sub = self.queue.submit([enc.finish()]);

        let slice = t.readback.slice(..);
        let (tx, rx) = std::sync::mpsc::channel();
        slice.map_async(wgpu::MapMode::Read, move |r| {
            let _ = tx.send(r);
        });
        self.device.poll(wgpu::PollType::Wait { submission_index: sub, timeout: None }).map_err(|e| anyhow!("GPU wait: {e:?}"))?;
        rx.recv().context("readback")?.map_err(|e| anyhow!("map: {e:?}"))?;
        let mut out = vec![0u8; (width * height * 4) as usize];
        {
            let data = slice.get_mapped_range().map_err(|e| anyhow!("mapped range: {e:?}"))?;
            let row = (width * 4) as usize;
            for y in 0..height as usize {
                let src = y * t.padded_row as usize;
                out[y * row..(y + 1) * row].copy_from_slice(&data[src..src + row]);
            }
        }
        t.readback.unmap();
        Ok(out)
    }

    /// Eye, target, up, vertical field of view (deg), and which onboard view the camera is in (if any)
    fn camera(&mut self, scene: &Scene3d) -> (Vec3, Vec3, Vec3, f32, Option<Onboard>) {
        match scene.camera {
            Camera3d::Free { eye, target, fov_deg } => (eye, target, Vec3::Y, fov_deg, None),
            Camera3d::Onboard { car, mount, head, look_yaw } => {
                let Some(p) = scene.cars.get(car) else {
                    return (Vec3::new(0.0, 50.0, 0.0), Vec3::ZERO, Vec3::Z, 60.0, None);
                };
                let m = Self::car_matrix(p);
                let gc = self.car(&p.look);
                let mt = match mount {
                    Onboard::Cockpit => gc.model.cockpit,
                    Onboard::TCam => gc.model.tcam,
                };
                let pos = mt.pos + head;
                let pitch = mt.pitch_deg.to_radians();
                let dir_local = Vec3::new(-look_yaw.sin() * pitch.cos(), pitch.sin(), look_yaw.cos() * pitch.cos());
                let eye = m.transform_point3(pos);
                let target = m.transform_point3(pos + dir_local);
                let up = m.transform_vector3(Vec3::Y).normalize();
                (eye, target, up, mt.fov_deg, Some(mount))
            }
            Camera3d::Chase { car, yaw, dist, height } => {
                let Some(p) = scene.cars.get(car) else {
                    return (Vec3::new(0.0, 50.0, 0.0), Vec3::ZERO, Vec3::Z, 60.0, None);
                };
                let h = self.car(&p.look).model.chase_height;
                let dir = Vec3::new(yaw.cos(), 0.0, yaw.sin());
                let eye = p.pos - dir * dist + Vec3::Y * (height + h * 0.5);
                let target = p.pos + dir * 3.5 + Vec3::Y * (h * 0.75);
                (eye, target, Vec3::Y, 52.0, None)
            }
        }
    }

    fn collect(&mut self, scene: &Scene3d, inside: Option<Onboard>) -> Result<Vec<DrawItem>> {
        let mut items = Vec::new();
        let tr = self.track.as_ref().ok_or_else(|| anyhow!("no circuit set"))?;
        items.push(DrawItem { mesh: tr.ground.clone(), model: Mat4::IDENTITY, tint: Vec4::ONE, shadow: false });
        items.push(DrawItem { mesh: tr.scenery.clone(), model: Mat4::IDENTITY, tint: Vec4::ONE, shadow: true });
        let lamps = tr.lamps.clone();
        let lamp = tr.lamp.clone();
        for (k, m) in lamps.iter().enumerate() {
            let lit = (k as u32) < scene.lights;
            items.push(DrawItem { mesh: lamp.clone(), model: *m, tint: Vec4::new(1.0, 1.0, 1.0, if lit { 1.0 } else { 0.015 }), shadow: false });
        }
        let onboard_car = match scene.camera {
            Camera3d::Onboard { car, .. } => Some(car),
            _ => None,
        };
        let mut dynamic = Builder::new();
        for (i, p) in scene.cars.iter().enumerate() {
            let m = Self::car_matrix(p);
            let is_cam_car = onboard_car == Some(i);
            let gc = self.car(&p.look);
            let model = &gc.model;
            items.push(DrawItem { mesh: gc.body.clone(), model: m, tint: Vec4::ONE, shadow: true });
            let in_cockpit = is_cam_car && inside == Some(Onboard::Cockpit);
            if let Some(g) = &gc.glass {
                if !in_cockpit {
                    items.push(DrawItem { mesh: g.clone(), model: m, tint: Vec4::ONE, shadow: true });
                }
            }
            if !in_cockpit {
                items.push(DrawItem { mesh: gc.driver.clone(), model: m, tint: Vec4::ONE, shadow: true });
            }
            items.push(DrawItem { mesh: gc.brake_lights.clone(), model: m, tint: Vec4::new(1.0, 1.0, 1.0, 0.12 + 0.88 * p.brake.clamp(0.0, 1.0)), shadow: false });
            if let Some(f) = &gc.flap {
                let base = if p.look.style == Style::OpenWheel { 0.42 } else { 0.25 };
                let ang = base * (1.0 - 0.85 * p.flap_open.clamp(0.0, 1.0));
                items.push(DrawItem { mesh: f.clone(), model: m * model.flap_pivot * Mat4::from_rotation_x(ang), tint: Vec4::ONE, shadow: true });
            }
            // Wheels: at the physics' corners, steered and rolling
            for (k, w) in p.wheels.iter().enumerate() {
                let front = k < 2;
                let r = if front { p.look.front_radius } else { p.look.rear_radius };
                let pos = Vec3::new(-w.py, r + w.lift, w.px);
                let wm = m * Mat4::from_translation(pos) * Mat4::from_rotation_y(-w.steer) * Mat4::from_rotation_x(w.spin);
                let mesh = if front { gc.wheel_front.clone() } else { gc.wheel_rear.clone() };
                items.push(DrawItem { mesh, model: wm, tint: Vec4::ONE, shadow: true });
            }
            // Steering wheel
            let sw = m * model.steering_pivot * Mat4::from_rotation_z(p.steer_input.clamp(-1.0, 1.0) * 1.45);
            items.push(DrawItem { mesh: gc.steering.clone(), model: sw, tint: Vec4::ONE, shadow: true });
            if is_cam_car {
                // Shift lights, gear and speed on the wheel's screen, and the driver's arms
                let model = &self.cars.get(&p.look.key()).expect("cached").model;
                cockpit_dynamics(&mut dynamic, model, p, m, sw, in_cockpit);
            }
        }
        if !dynamic.data.idx.is_empty() {
            if let Some(mesh) = self.upload(&dynamic.data) {
                items.push(DrawItem { mesh, model: Mat4::IDENTITY, tint: Vec4::ONE, shadow: true });
            }
        }
        Ok(items)
    }
}

/// The parts of the cockpit that change every frame, built straight in world space
fn cockpit_dynamics(b: &mut Builder, model: &CarModel, p: &CarPose, car: Mat4, wheel: Mat4, arms: bool) {
    // Shift lights: green, red, blue across the brow as the revs climb
    let (centre, span, count) = model.leds;
    let lit = ((p.rpm_frac - 0.72) / 0.26 * count as f32).clamp(0.0, count as f32);
    let flash = p.rpm_frac > 0.985;
    b.xf = wheel;
    for k in 0..count {
        let x = -span * 0.5 + span * k as f32 / (count - 1).max(1) as f32;
        let on = (k as f32) < lit;
        let col = if flash {
            0x4da6ff
        } else if k < count / 3 {
            0x00e060
        } else if k < 2 * count / 3 {
            0xff2030
        } else {
            0x4d80ff
        };
        b.set(if on { Mat::glow(col, 7.0) } else { Mat::glow(0x101010, 0.2) });
        let c = centre + Vec3::new(-x, 0.0, -0.0005);
        b.cuboid(c, Vec3::new(span / count as f32 * 0.7, 0.007, 0.002));
    }
    // Gear, big, and speed under it
    let (sc, size) = model.screen;
    let gear = match p.gear {
        g if g < 0 => "R".to_string(),
        0 => "N".to_string(),
        g => g.to_string(),
    };
    b.set(Mat::glow(0xf5f7fa, 3.0));
    // Seen from the driver (at -Z), the screen's right is -X
    digits::draw_number(b, &gear, sc + Vec3::new(0.0, size.y * 0.12, -0.0008), Vec3::NEG_X, Vec3::Y, size.y * 0.52, size.y * 0.075);
    b.set(Mat::glow(0xccff00, 2.5));
    digits::draw_number(b, &format!("{:.0}", p.speed_kmh.max(0.0)), sc + Vec3::new(0.0, -size.y * 0.34, -0.0008), Vec3::NEG_X, Vec3::Y, size.y * 0.2, size.y * 0.035);
    b.xf = Mat4::IDENTITY;

    if arms {
        // Forearms from the gloves back to the elbows, low and wide (the upper arms are out of sight)
        b.set(Mat::plain(model.suit, 0.85, 0.0));
        let _ = model.shoulders;
        for (k, &g) in model.grips.iter().enumerate() {
            let side = if k == 0 { 1.0 } else { -1.0 };
            let grip = wheel.transform_point3(g);
            let local_grip = car.inverse().transform_point3(grip);
            let elbow = car.transform_point3(local_grip + Vec3::new(side * 0.13, -0.15, -0.24));
            let wrist = grip.lerp(elbow, 0.18);
            b.tube(&[grip, wrist, elbow], 0.026, 6, 8);
        }
    }
}

/// The game's surface textures (public/surface), as one array: asphalt height and normal/roughness, gravel height
/// and normal, grass normal, concrete normal, kerb height and normal; mipmapped
fn surface_textures(device: &wgpu::Device, queue: &wgpu::Queue) -> Result<wgpu::TextureView> {
    const SIZE: u32 = 512;
    let files: [&[u8]; 8] = [
        include_bytes!("../../../public/surface/asphalt-h.jpg"),
        include_bytes!("../../../public/surface/asphalt-nr.jpg"),
        include_bytes!("../../../public/surface/gravel-h.jpg"),
        include_bytes!("../../../public/surface/gravel-nr.jpg"),
        include_bytes!("../../../public/surface/grass-nr.jpg"),
        include_bytes!("../../../public/surface/concrete-nr.jpg"),
        include_bytes!("../../../public/surface/kerb-h.jpg"),
        include_bytes!("../../../public/surface/kerb-nr.jpg"),
    ];
    let mips = SIZE.ilog2() + 1;
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("surfaces"),
        size: wgpu::Extent3d { width: SIZE, height: SIZE, depth_or_array_layers: files.len() as u32 },
        mip_level_count: mips,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Rgba8Unorm,
        usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_DST,
        view_formats: &[],
            texture_binding_view_dimension: None,
    });
    for (layer, bytes) in files.iter().enumerate() {
        let img = image::load_from_memory_with_format(bytes, image::ImageFormat::Jpeg).context("surface texture")?.to_rgba8();
        let mut level = if img.width() != SIZE { image::imageops::resize(&img, SIZE, SIZE, image::imageops::FilterType::Triangle) } else { img };
        for mip in 0..mips {
            let s = SIZE >> mip;
            if mip > 0 {
                level = image::imageops::resize(&level, s, s, image::imageops::FilterType::Triangle);
            }
            queue.write_texture(
                wgpu::TexelCopyTextureInfo { texture: &tex, mip_level: mip, origin: wgpu::Origin3d { x: 0, y: 0, z: layer as u32 }, aspect: wgpu::TextureAspect::All },
                level.as_raw(),
                wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(4 * s), rows_per_image: Some(s) },
                wgpu::Extent3d { width: s, height: s, depth_or_array_layers: 1 },
            );
        }
    }
    Ok(tex.create_view(&wgpu::TextureViewDescriptor { dimension: Some(wgpu::TextureViewDimension::D2Array), ..Default::default() }))
}

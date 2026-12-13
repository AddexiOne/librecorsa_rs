//! The 3D view inside the gpui window: the renderer draws off screen and its frame is painted as an image under the
//! HUD, every frame (gpui has no hook for a foreign GPU surface on Linux, so the frame goes through memory).

use gpui::{App, Bounds, Corners, Pixels, RenderImage, Window};
use librecorsa_core::track::Track;
use librecorsa_render3d::{CarPose, Camera3d, Renderer, Scene3d};
use std::cell::RefCell;
use std::rc::Rc;
use std::sync::Arc;
use std::time::Instant;

#[derive(Default)]
pub struct View3d {
    renderer: Option<Renderer>,
    /// Why the 3D view could not start (the map is drawn instead)
    pub failed: Option<String>,
    /// The frame on screen, dropped from gpui's atlas once the next one is painted
    last: Option<Arc<RenderImage>>,
    pub frame_ms: f64,
    pub adapter: String,
}

pub type Shared = Rc<RefCell<View3d>>;

impl View3d {
    pub fn shared() -> Shared {
        Rc::new(RefCell::new(View3d::default()))
    }

    fn renderer(&mut self) -> Option<&mut Renderer> {
        if self.renderer.is_none() && self.failed.is_none() {
            match Renderer::new() {
                Ok(r) => {
                    self.adapter = r.adapter_name.clone();
                    eprintln!("3D view: {} (MSAA {}x)", r.adapter_name, r.samples());
                    self.renderer = Some(r);
                }
                Err(e) => {
                    eprintln!("3D view unavailable: {e:#}");
                    self.failed = Some(format!("{e:#}"));
                }
            }
        }
        self.renderer.as_mut()
    }
}

pub struct Frame3d {
    pub track: Arc<Track>,
    pub cars: Vec<CarPose>,
    pub camera: Camera3d,
    pub lights: u32,
    pub time: f32,
    pub render_scale: f32,
    pub shadows: bool,
}

/// Paints the 3D frame into `bounds`; false when it could not (the caller draws the map instead)
pub fn paint(view: &Shared, frame: &Frame3d, bounds: Bounds<Pixels>, window: &mut Window, _cx: &mut App) -> bool {
    let mut v = view.borrow_mut();
    let scale = window.scale_factor() * frame.render_scale.clamp(0.25, 1.0);
    let w = (f32::from(bounds.size.width) * scale).round().max(16.0) as u32;
    let h = (f32::from(bounds.size.height) * scale).round().max(16.0) as u32;
    let started = Instant::now();
    let Some(r) = v.renderer() else { return false };
    r.shadows = frame.shadows;
    r.set_track(&frame.track);
    let scene = Scene3d { cars: &frame.cars, camera: frame.camera, lights: frame.lights, time: frame.time };
    let bytes = match r.render(&scene, w, h) {
        Ok(b) => b,
        Err(e) => {
            eprintln!("3D frame failed: {e:#}");
            v.failed = Some(format!("{e:#}"));
            return false;
        }
    };
    let Some(buf) = image::RgbaImage::from_raw(w, h, bytes) else { return false };
    let img = Arc::new(RenderImage::new(smallvec::smallvec![image::Frame::new(buf)]));
    let _ = window.paint_image(bounds, bounds, Corners::default(), img.clone(), 0, false);
    if let Some(prev) = v.last.replace(img) {
        let _ = window.drop_image(prev);
    }
    v.frame_ms = v.frame_ms * 0.9 + started.elapsed().as_secs_f64() * 1000.0 * 0.1;
    true
}

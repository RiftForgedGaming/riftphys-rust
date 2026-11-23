//! riftphys-vis-tool: RiftPhys Visualizer (winit 0.30 + riftphys-render/wgpu 22.0 + egui 0.29).
//!
//! Default: runs a demo scene in-process, stepping a RiftPhys `World` at a fixed rate.
//!   riftphys-vis-tool [--scene pyramid|drop|chain] [--hz 60|120|240]
//! `--listen`: draws entities streamed by an external program over UDP 127.0.0.1:49111 (an array
//! of `NetEnt`), and sends gravity/drop/reset commands to 127.0.0.1:49112.
use std::sync::Arc;
use std::{collections::HashSet, time::Instant};
use glam::{Vec3, Quat};
use parking_lot::Mutex;
use winit::{
    application::ApplicationHandler,
    dpi::{LogicalSize, PhysicalSize},
    keyboard::{KeyCode, PhysicalKey},
    window::{Window, WindowAttributes, WindowId, CursorGrabMode},
};
use winit::event::{ElementState, WindowEvent, KeyEvent, MouseButton, DeviceEvent, DeviceId};
use winit::event_loop::{ActiveEventLoop, EventLoop, DeviceEvents};
use riftphys_geom::Shape;
use riftphys_render::{Renderer, Instance};

use egui_wgpu::Renderer as EguiRenderPass;
use egui_wgpu::ScreenDescriptor;
use egui_winit::State as EguiWinitState;

mod scene;
use scene::{Sim, SceneKind, RATES_HZ};

const FEED_ADDR: &str = "127.0.0.1:49111";
const COMMAND_ADDR: &str = "127.0.0.1:49112";

/// One streamed entity. `kind`: 1 sphere (sx = r), 2 box (sx, sy, sz = half-extents),
/// 3 capsule along local Y (sx = r, sy = half-height).
#[repr(C)]
#[derive(Copy, Clone, Debug)]
pub struct NetEnt {
    pub id: u32, pub kind: u32,
    pub px: f32, pub py: f32, pub pz: f32,
    pub qx: f32, pub qy: f32, pub qz: f32, pub qw: f32,
    pub sx: f32, pub sy: f32, pub sz: f32,
}

/// Sent to the external feeder in `--listen` mode.
#[repr(C)]
#[derive(Copy, Clone, Debug)]
pub struct FeedCommand {
    pub gravity_y: f32,
    pub drop_height: f32,
    pub force_reset: u32,
}

enum Mode {
    Local { sim: Sim, paused: bool, step_request: bool },
    Listen {
        feed: Option<std::net::UdpSocket>,
        commands: Option<std::net::UdpSocket>,
        ents: Arc<Mutex<Vec<NetEnt>>>,
        drop_height: f32,
    },
}

struct App {
    mode: Mode,
    renderer: Option<Renderer>,
    window: Option<Arc<Window>>,
    last: Instant,
    pressed: HashSet<KeyCode>,
    rmb_down: bool,
    base_speed: f32,
    speed_step: usize,
    gravity_y: f32,
    undrawn: usize,

    egui_ctx: egui::Context,
    egui_winit_state: Option<EguiWinitState>,
    egui_renderer: Option<EguiRenderPass>,
}

const SPEED_STEPS: [f32; 10] = [1.0, 1.5, 2.0, 3.0, 5.0, 8.0, 12.0, 20.0, 35.0, 50.0];

fn arg_value(args: &[String], key: &str) -> Option<String> {
    args.iter().position(|a| a == key).and_then(|i| args.get(i + 1).cloned())
}

impl App {
    fn new() -> Self {
        let args: Vec<String> = std::env::args().collect();
        let gravity_y = -9.81;

        let mode = if args.iter().any(|a| a == "--listen") {
            let feed = std::net::UdpSocket::bind(FEED_ADDR).ok();
            match &feed {
                Some(s) => { s.set_nonblocking(true).ok(); eprintln!("Listening for entities on UDP {FEED_ADDR}"); }
                None => eprintln!("Couldn't bind UDP {FEED_ADDR}; is another visualizer open?"),
            }
            Mode::Listen {
                feed,
                commands: std::net::UdpSocket::bind("127.0.0.1:0").ok(),
                ents: Arc::new(Mutex::new(Vec::new())),
                drop_height: 0.005,
            }
        } else {
            let kind = arg_value(&args, "--scene")
                .map(|s| SceneKind::from_name(&s).unwrap_or_else(|| {
                    eprintln!("Unknown scene `{s}`; use pyramid, drop or chain. Starting the pyramid.");
                    SceneKind::Pyramid
                }))
                .unwrap_or(SceneKind::Pyramid);
            let hz = arg_value(&args, "--hz").and_then(|s| s.parse::<f32>().ok())
                .filter(|h| RATES_HZ.contains(h)).unwrap_or(120.0);
            Mode::Local { sim: Sim::new(kind, hz, gravity_y), paused: false, step_request: false }
        };

        Self {
            mode,
            window: None,
            renderer: None,
            last: Instant::now(),
            pressed: HashSet::new(),
            rmb_down: false,
            base_speed: 5.0,
            speed_step: 0,
            gravity_y,
            undrawn: 0,
            egui_ctx: egui::Context::default(),
            egui_winit_state: None,
            egui_renderer: None,
        }
    }

    fn home_camera(&mut self) {
        let local = matches!(self.mode, Mode::Local { .. });
        if let Some(r) = self.renderer.as_mut() {
            if local {
                // Demo scenes sit at the origin: look down -Z at them.
                r.camera.eye = Vec3::new(0.0, 3.5, 12.0);
                r.camera.yaw = (-90_f32).to_radians();
                r.camera.pitch = (-12_f32).to_radians();
            } else {
                r.camera.eye = Vec3::new(-6.0, 4.0, 6.0);
                r.camera.yaw = 45_f32.to_radians();
                r.camera.pitch = (-15_f32).to_radians();
            }
        }
    }

    fn send_command(&self, force_reset: u32) {
        if let Mode::Listen { commands: Some(sock), drop_height, .. } = &self.mode {
            let cmd = FeedCommand { gravity_y: self.gravity_y, drop_height: *drop_height, force_reset };
            let bytes: &[u8] = unsafe {
                std::slice::from_raw_parts(&cmd as *const _ as *const u8, std::mem::size_of::<FeedCommand>())
            };
            let _ = sock.send_to(bytes, COMMAND_ADDR);
        }
    }

    fn on_resize(&mut self, size: PhysicalSize<u32>) {
        if let Some(r) = self.renderer.as_mut() {
            r.resize(size.width.max(1), size.height.max(1));
        }
    }

    fn handle_key(&mut self, ke: &KeyEvent, el: &ActiveEventLoop) {
        if let PhysicalKey::Code(code) = ke.physical_key {
            match ke.state {
                ElementState::Pressed => {
                    match code {
                        KeyCode::Escape => { el.exit(); return; }
                        KeyCode::KeyR   => self.home_camera(),
                        KeyCode::Space if !ke.repeat => {
                            if let Mode::Local { paused, .. } = &mut self.mode { *paused = !*paused; }
                        }
                        KeyCode::Period => {
                            if let Mode::Local { paused: true, step_request, .. } = &mut self.mode { *step_request = true; }
                        }
                        KeyCode::BracketLeft => { if self.speed_step > 0 { self.speed_step -= 1; } }
                        KeyCode::BracketRight => { if self.speed_step + 1 < SPEED_STEPS.len() { self.speed_step += 1; } }
                        KeyCode::Digit1 => { self.speed_step = 0; }
                        KeyCode::Digit2 => { self.speed_step = 2; }
                        KeyCode::Digit3 => { self.speed_step = 4; }
                        KeyCode::Digit4 => { self.speed_step = 7; }
                        KeyCode::Digit5 => { self.speed_step = 9; }
                        _ => {}
                    }
                    self.pressed.insert(code);
                }
                ElementState::Released => { self.pressed.remove(&code); }
            }
        }
    }

    fn handle_mouse(&mut self, event: &WindowEvent) {
        let window = match self.window.as_ref() { Some(w) => w, None => return };
        if let WindowEvent::MouseInput { state, button: MouseButton::Right, .. } = *event {
            self.rmb_down = state == ElementState::Pressed;
            let _ = window.set_cursor_grab(if self.rmb_down { CursorGrabMode::Locked } else { CursorGrabMode::None });
            window.set_cursor_visible(!self.rmb_down);
        }
    }

    fn update_camera(&mut self, dt: f32) {
        let mut dir = Vec3::ZERO;
        let shift_down = self.pressed.contains(&KeyCode::ShiftLeft) || self.pressed.contains(&KeyCode::ShiftRight);

        if let Some(r) = self.renderer.as_mut() {
            if self.pressed.contains(&KeyCode::KeyW) { dir += r.camera.forward(); }
            if self.pressed.contains(&KeyCode::KeyS) { dir -= r.camera.forward(); }
            if self.pressed.contains(&KeyCode::KeyD) { dir += r.camera.right();   }
            if self.pressed.contains(&KeyCode::KeyA) { dir -= r.camera.right();   }
            if self.pressed.contains(&KeyCode::KeyE) { dir += Vec3::Y; }
            if self.pressed.contains(&KeyCode::KeyQ) { dir -= Vec3::Y; }

            if dir.length_squared() > 1e-6 {
                let step_scale = SPEED_STEPS[self.speed_step];
                let boost = if shift_down { 1.5 } else { 1.0 };
                let speed = self.base_speed * step_scale * boost;
                r.camera.eye += dir.normalize() * speed * dt;
            }
        }
    }

    fn advance(&mut self, dt_real: f32) {
        if let Mode::Local { sim, paused, step_request } = &mut self.mode {
            if *paused {
                if *step_request { sim.step_once(); *step_request = false; }
            } else {
                sim.advance(dt_real);
            }
        }
    }

    fn collect_instances(&mut self) -> Vec<Instance> {
        let mut out = Vec::new();
        match &self.mode {
            Mode::Local { sim, .. } => { self.undrawn = sim.instances(&mut out); }
            Mode::Listen { ents, .. } => {
                let ents = ents.lock();
                for e in ents.iter() {
                    let p = Vec3::new(e.px, e.py, e.pz);
                    let q = Quat::from_xyzw(e.qx, e.qy, e.qz, e.qw).normalize();
                    let shape = match e.kind {
                        1 => Shape::Sphere { r: e.sx },
                        2 => Shape::Box { hx: e.sx, hy: e.sy, hz: e.sz },
                        3 => Shape::Capsule { r: e.sx, hh: e.sy },
                        _ => Shape::Sphere { r: 0.25 },
                    };
                    let color = if e.id == 0 { Vec3::new(0.32, 0.33, 0.36) } else { scene::color_of(&shape) };
                    scene::push_shape(&mut out, &shape, p, q, color);
                }
            }
        }
        out
    }

    /// The control panel. Returns (gravity or feeder setting changed, reset requested, new scene,
    /// new rate).
    fn panel(&mut self) -> (bool, bool, Option<SceneKind>, Option<f32>) {
        let mut gravity = self.gravity_y;
        let mut feed_dirty = false;
        let mut reset = false;
        let mut new_scene = None;
        let mut new_hz = None;
        let undrawn = self.undrawn;
        let ctx = self.egui_ctx.clone();
        let mode = &mut self.mode;

        egui::Window::new("RiftPhys Visualizer")
            .default_pos(egui::pos2(16.0, 16.0))
            .resizable(false)
            .show(&ctx, |ui| {
                match mode {
                    Mode::Local { sim, paused, step_request } => {
                        let mut kind = sim.kind;
                        egui::ComboBox::from_label("Scene")
                            .selected_text(kind.label())
                            .show_ui(ui, |ui| {
                                for k in SceneKind::ALL { ui.selectable_value(&mut kind, k, k.label()); }
                            });
                        if kind != sim.kind { new_scene = Some(kind); }

                        let mut hz = sim.hz;
                        ui.horizontal(|ui| {
                            ui.label("Rate");
                            for h in RATES_HZ { ui.selectable_value(&mut hz, h, format!("{h} Hz")); }
                        });
                        if hz != sim.hz { new_hz = Some(hz); }

                        ui.add(egui::Slider::new(&mut gravity, -20.0..=0.0).text("Gravity y (m/s²)"));

                        ui.horizontal(|ui| {
                            if ui.button(if *paused { "Run" } else { "Pause" }).clicked() { *paused = !*paused; }
                            if ui.add_enabled(*paused, egui::Button::new("Step")).clicked() { *step_request = true; }
                            if ui.button("Reset").clicked() { reset = true; }
                        });

                        ui.separator();
                        ui.label(format!("Bodies {}   Colliders {}", sim.world.num_bodies(), sim.world.num_colliders().len()));
                        ui.label(format!("Sim time {:.2} s   Tick {}", sim.sim_time(), sim.ticks));
                        ui.label(format!("Step {:.3} ms (avg)", sim.step_ms_ema));
                        if undrawn > 0 { ui.label(format!("{undrawn} triangle colliders aren't drawn")); }
                    }
                    Mode::Listen { ents, drop_height, feed, .. } => {
                        ui.label(if feed.is_some() { format!("Listening on UDP {FEED_ADDR}") } else { format!("UDP {FEED_ADDR} unavailable") });
                        ui.label(format!("Entities {}", ents.lock().len()));
                        ui.separator();
                        ui.label(format!("Feeder commands go to {COMMAND_ADDR}"));
                        ui.add(egui::Slider::new(&mut gravity, -20.0..=0.0).text("Gravity y (m/s²)"));
                        let mut d = *drop_height;
                        ui.add(egui::Slider::new(&mut d, 0.0..=1.0).text("Drop height (m)"));
                        if d != *drop_height { *drop_height = d; feed_dirty = true; }
                        if ui.button("Reset feeder").clicked() { reset = true; }
                    }
                }
                ui.separator();
                ui.small("Hold RMB + mouse: look · WASD/QE: move · [ ]: speed · R: camera home");
                ui.small("Space: pause · . (period): step when paused · Esc: quit");
            });

        let gravity_changed = gravity != self.gravity_y;
        self.gravity_y = gravity;
        (gravity_changed || feed_dirty, reset, new_scene, new_hz)
    }

    fn render(&mut self) {
        if self.renderer.is_none() || self.egui_winit_state.is_none() || self.egui_renderer.is_none() { return; }
        let window = match self.window.as_ref() { Some(w) => w.clone(), None => return };

        let instances = self.collect_instances();

        let raw_input = self.egui_winit_state.as_mut().unwrap().take_egui_input(window.as_ref());
        self.egui_ctx.begin_pass(raw_input);
        let (gravity_changed, reset, new_scene, new_hz) = self.panel();
        let full_output = self.egui_ctx.end_pass();

        // Apply the panel's changes after drawing it, so they show from the next frame.
        let listen_changed = matches!(self.mode, Mode::Listen { .. }) && (gravity_changed || reset);
        if let Mode::Local { sim, .. } = &mut self.mode {
            if let Some(k) = new_scene {
                *sim = Sim::new(k, sim.hz, self.gravity_y);
            } else if reset {
                *sim = Sim::new(sim.kind, sim.hz, self.gravity_y);
            }
            if let Some(h) = new_hz { sim.hz = h; }
            if gravity_changed { sim.world.set_gravity(Vec3::new(0.0, self.gravity_y, 0.0)); }
        }
        if listen_changed { self.send_command(reset as u32); }

        if let Some(state) = self.egui_winit_state.as_mut() {
            state.handle_platform_output(window.as_ref(), full_output.platform_output);
        }

        let r = self.renderer.as_mut().unwrap();
        let egui_renderer = self.egui_renderer.as_mut().unwrap();
        let paint_jobs = self.egui_ctx.tessellate(full_output.shapes, full_output.pixels_per_point);
        let screen_descriptor = ScreenDescriptor {
            size_in_pixels: [r.width(), r.height()],
            pixels_per_point: full_output.pixels_per_point,
        };

        for (id, image_delta) in &full_output.textures_delta.set {
            egui_renderer.update_texture(r.device(), r.queue(), *id, image_delta);
        }

        match r.render(&instances, egui_renderer, &paint_jobs, &screen_descriptor) {
            Ok(()) => {}
            Err(wgpu::SurfaceError::Lost | wgpu::SurfaceError::Outdated) => {
                r.resize(window.inner_size().width.max(1), window.inner_size().height.max(1));
            }
            Err(wgpu::SurfaceError::OutOfMemory) => std::process::exit(1),
            Err(_) => {}
        }

        for id in &full_output.textures_delta.free {
            egui_renderer.free_texture(id);
        }
    }
}

impl ApplicationHandler for App {
    fn device_event(&mut self, _el: &ActiveEventLoop, _id: DeviceId, event: DeviceEvent) {
        if !self.rmb_down { return; }
        if let DeviceEvent::MouseMotion { delta: (dx, dy) } = event {
            if let Some(r) = self.renderer.as_mut() {
                r.camera.add_yaw_pitch(-(dx as f32) * 0.0018, -(dy as f32) * 0.0018);
            }
        }
    }

    fn resumed(&mut self, el: &ActiveEventLoop) {
        if self.window.is_some() { return; }
        let attrs = WindowAttributes::default()
            .with_title("RiftPhys Visualizer")
            .with_inner_size(LogicalSize::new(1280.0, 800.0));

        let window = Arc::new(el.create_window(attrs).expect("window"));
        el.listen_device_events(DeviceEvents::Always);

        let mut renderer = pollster::block_on(Renderer::new(window.clone()));
        renderer.resize(window.inner_size().width.max(1), window.inner_size().height.max(1));

        let egui_winit_state = EguiWinitState::new(
            self.egui_ctx.clone(),
            egui::viewport::ViewportId::ROOT,
            &window,
            Some(window.scale_factor() as f32),
            None,
            None,
        );

        let egui_renderer = EguiRenderPass::new(renderer.device(), renderer.format(), None, 1, false);

        self.renderer = Some(renderer);
        self.window   = Some(window);
        self.egui_winit_state = Some(egui_winit_state);
        self.egui_renderer = Some(egui_renderer);
        self.home_camera();
        self.last = Instant::now();
    }

    fn window_event(&mut self, el: &ActiveEventLoop, id: WindowId, event: WindowEvent) {
        if self.window.as_ref().map(|w| w.id()) != Some(id) { return; }

        if let Some(state) = self.egui_winit_state.as_mut() {
            let res = state.on_window_event(self.window.as_ref().unwrap(), &event);
            if res.consumed { return; }
        }

        match event {
            WindowEvent::CloseRequested => el.exit(),
            WindowEvent::Resized(sz) => self.on_resize(sz),
            WindowEvent::RedrawRequested => {
                let now = Instant::now();
                let dt_real = (now - self.last).as_secs_f32();
                self.last = now;

                self.update_camera(dt_real);
                self.advance(dt_real);
                self.render();
            }
            WindowEvent::KeyboardInput { event: ref ke, .. } => self.handle_key(ke, el),
            _ => self.handle_mouse(&event),
        }
    }

    fn about_to_wait(&mut self, _el: &ActiveEventLoop) {
        if let Mode::Listen { feed: Some(sock), ents, .. } = &self.mode {
            let mut buf = [0u32; 16384];
            let byte_buf = unsafe {
                std::slice::from_raw_parts_mut(buf.as_mut_ptr() as *mut u8, 65536)
            };

            while let Ok((amt, _)) = sock.recv_from(byte_buf) {
                let n_ents = amt / std::mem::size_of::<NetEnt>();
                let slice = unsafe {
                    std::slice::from_raw_parts(buf.as_ptr() as *const NetEnt, n_ents)
                };
                let mut out = ents.lock();
                out.clear();
                out.extend_from_slice(slice);
            }
        }

        if let Some(win) = self.window.as_ref() { win.request_redraw(); }
    }
}

fn main() -> anyhow::Result<()> {
    let event_loop = EventLoop::new()?;
    let mut app = App::new();
    event_loop.run_app(&mut app)?;
    Ok(())
}

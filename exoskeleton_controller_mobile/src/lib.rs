mod ble;
mod interaction;
mod model;
mod pages;
mod profile;
mod protocol;
mod record;
mod record_file;
mod signals;
use eframe::egui;
use std::time::{Duration, Instant};

#[derive(Clone, Copy, PartialEq)]
enum Page {
    Connect,
    Config,
    Angle,
    Auto,
    Signals,
    Record,
}
struct App {
    ble: ble::Ble,
    page: Page,
    devices: Vec<ble::Device>,
    selected: String,
    connected: Option<String>,
    busy: bool,
    error: String,
    state: protocol::State,
    runtime: protocol::Runtime,
    ratio: f32,
    direction: i8,
    dynamics: [f32; 4],
    model: Option<model::Model>,
    target: f32,
    drag_start: Option<(interaction::SurfacePoint, f32)>,
    drag_marker: Option<interaction::SurfacePoint>,
    last_target: Instant,
    profiles: Vec<profile::Summary>,
    draft: profile::Profile,
    draft_slot: u8,
    draft_revision: u32,
    edit_board: u8,
    draft_device: Option<String>,
    auto_slot: u8,
    signal_slot: u8,
    signal_mask: u8,
    window_text: String,
    graphs: signals::Graphs,
    record: record::Recording,
    active_profile: Option<profile::Summary>,
    active_lookup: Option<(u8, u32)>,
    catalog_requested: bool,
    detector_timing: String,
}
impl App {
    fn new(context: &eframe::CreationContext<'_>) -> Self {
        context.egui_ctx.set_visuals(egui::Visuals::dark());
        context.egui_ctx.style_mut(|style| {
            for (text, size) in [
                (egui::TextStyle::Body, 18.),
                (egui::TextStyle::Button, 18.),
                (egui::TextStyle::Heading, 24.),
                (egui::TextStyle::Small, 16.),
                (egui::TextStyle::Monospace, 18.),
            ] {
                style.text_styles.insert(
                    text,
                    egui::FontId::new(size, egui::FontFamily::Proportional),
                );
            }
            style.spacing.interact_size = egui::vec2(48., 48.);
            style.spacing.button_padding = egui::vec2(14., 10.);
            style.spacing.item_spacing = egui::vec2(12., 10.);
            style.spacing.scroll.bar_width = 14.;
            style.spacing.scroll.handle_min_length = 48.;
        });
        let result = context
            .wgpu_render_state
            .as_ref()
            .ok_or("wgpu renderer unavailable".to_owned())
            .and_then(model::Model::new);
        let (model, error) = match result {
            Ok(model) => (Some(model), String::new()),
            Err(e) => (None, e),
        };
        Self {
            ble: ble::Ble::new(),
            page: Page::Connect,
            devices: Vec::new(),
            selected: String::new(),
            connected: None,
            busy: false,
            error,
            state: Default::default(),
            runtime: protocol::Runtime {
                pineapple_mode: true,
                ..Default::default()
            },
            ratio: 1.,
            direction: 1,
            dynamics: [40., 720., 7200., 0.5],
            model,
            target: 0.,
            drag_start: None,
            drag_marker: None,
            last_target: Instant::now(),
            profiles: Vec::new(),
            draft: Default::default(),
            draft_slot: 0,
            draft_revision: 0,
            edit_board: 0,
            draft_device: None,
            auto_slot: 0,
            signal_slot: 0,
            signal_mask: 1,
            window_text: "1.5".into(),
            graphs: Default::default(),
            record: Default::default(),
            active_profile: None,
            active_lookup: None,
            catalog_requested: false,
            detector_timing: String::new(),
        }
    }
    fn send(&mut self, work: ble::Work) {
        match self.ble.send(work) {
            Ok(()) => {
                self.busy = true;
                self.error.clear();
            }
            Err(e) => self.error = e,
        }
    }
    fn events(&mut self) {
        for event in self.ble.events.try_iter().collect::<Vec<_>>() {
            match event {
                ble::Event::Devices(devices) => {
                    self.devices = devices;
                }
                ble::Event::Connected(identity) => {
                    if self
                        .draft_device
                        .as_ref()
                        .is_some_and(|device| device != &identity)
                    {
                        self.draft = Default::default();
                        self.draft_slot = 0;
                        self.draft_revision = 0;
                    }
                    self.draft_device = Some(identity.clone());
                    self.connected = Some(identity);
                    self.error.clear();
                }
                ble::Event::Settings(settings) => {
                    self.ratio = settings[0];
                    self.direction = settings[1] as i8;
                    self.dynamics.copy_from_slice(&settings[4..8]);
                }
                ble::Event::Disconnected => {
                    if self.record.locked() {
                        self.record.finish("Disconnected. Recording remains on SD; reconnect and use Save data or Load latest SD recording.");
                    }
                    self.connected = None;
                    self.page = Page::Connect;
                    self.busy = false;
                    self.drag_start = None;
                    self.runtime = Default::default();
                    self.state = Default::default();
                    self.graphs.clear();
                    self.profiles.clear();
                    self.auto_slot = 0;
                    self.signal_slot = 0;
                    self.active_profile = None;
                    self.active_lookup = None;
                    self.catalog_requested = false;
                }
                ble::Event::State(state) => {
                    self.state = state;
                    if self.drag_start.is_none() {
                        self.target = state.target;
                    }
                }
                ble::Event::Runtime(state) => {
                    if self.record.running
                        && state.recording
                        && self.record_epoch_matches(state.epoch)
                    {
                        self.record.confirmed = true;
                    }
                    if self.record.running && self.record.confirmed && !state.recording {
                        self.record
                            .finish("Recording ended on the device. The file remains on SD; use Save data to download.");
                    }
                    if self.runtime.epoch != state.epoch
                        || self.runtime.mode != state.mode
                        || self.runtime.slot != state.slot
                        || self.runtime.revision != state.revision
                    {
                        self.graphs.clear();
                    }
                    if state.mode != self.runtime.mode
                        || (state.mode == protocol::Mode::Auto
                            && (state.slot, state.revision)
                                != (self.runtime.slot, self.runtime.revision))
                    {
                        self.active_lookup = None;
                        self.active_profile = None;
                    }
                    if state.mode == protocol::Mode::Auto {
                        self.auto_slot = state.slot;
                    }
                    self.runtime = state;
                }
                ble::Event::Profiles(profiles) => {
                    self.profiles = profiles;
                    let first = self.profiles.first().map_or(0, |p| p.slot);
                    if !self.profiles.iter().any(|p| p.slot == self.auto_slot) {
                        self.auto_slot = first;
                    }
                    if !self.profiles.iter().any(|p| p.slot == self.signal_slot) {
                        self.signal_slot = first;
                    }
                }
                ble::Event::ProfileLoaded(summary, profile) => {
                    if summary.slot == profile::ACTIVE_PROFILE_SLOT {
                        if self.runtime.mode == protocol::Mode::Auto
                            && self.active_lookup == Some((self.runtime.slot, summary.revision))
                        {
                            self.active_profile = Some(summary);
                        }
                    } else {
                        self.draft_slot = summary.slot;
                        self.draft_revision = summary.revision;
                        self.draft = profile;
                        self.edit_board = self.draft.board;
                    }
                }
                ble::Event::ProfileSaved(summary, mut profile) => {
                    if self.draft_slot != summary.slot {
                        self.edit_board = profile.board;
                    }
                    profile.name.clone_from(&summary.name);
                    self.draft = profile;
                    self.draft_slot = summary.slot;
                    self.draft_revision = summary.revision;
                    if let Some(previous) =
                        self.profiles.iter_mut().find(|p| p.slot == summary.slot)
                    {
                        *previous = summary;
                    } else {
                        self.profiles.push(summary);
                        self.profiles.sort_by_key(|profile| profile.slot);
                    }
                    if self.auto_slot == 0 {
                        self.auto_slot = self.draft_slot;
                    }
                    if self.signal_slot == 0 {
                        self.signal_slot = self.draft_slot;
                    }
                }
                ble::Event::DetectorTiming(timing) => self.detector_timing = timing,
                ble::Event::RecordingStarted(epoch, started, id) => {
                    self.record.begin(epoch, started, id);
                }
                ble::Event::RecordingStopped => self
                    .record
                    .finish("Stopped. Saved on SD. Save data downloads the complete recording."),
                ble::Event::ManualRecorded(id, step, time) => {
                    self.record.manual_ack(id, step, time)
                }
                ble::Event::RecordingAvailable(id, size, error, complete, dropped) => {
                    self.record.id = id;
                    self.record.status = format!(
                        "SD recording {id:08x}: {size} bytes · finalized {complete} · SD error {error} · discarded {dropped}. Save data to download."
                    );
                }
                ble::Event::DownloadProgress(done, total) => {
                    self.record.status = format!(
                        "Downloading SD recording: {done} / {total} bytes ({:.0}%)",
                        f64::from(done) * 100. / f64::from(total)
                    )
                }
                ble::Event::RecordingDownloaded(path) => {
                    self.record.pending = false;
                    self.record.status = format!("Saved {}", path.display());
                }
                ble::Event::Error(e) => {
                    self.record.pending = false;
                    self.error = e;
                }
                ble::Event::Done => self.busy = false,
            }
        }
        for batch in self.ble.samples.try_iter() {
            self.record.push_preview(&batch);
            if self.runtime.mask & batch.subscription_bit() != 0
                && self.runtime.epoch == batch.epoch
            {
                self.graphs.push(batch);
            }
        }
        while let Some(manual) = self.record.manual_pending.front() {
            if self
                .ble
                .send(ble::Work::ManualRecording {
                    id: manual.id,
                    step: manual.step,
                    host_elapsed_us: manual.host_elapsed_us,
                })
                .is_err()
            {
                break;
            }
            self.record.manual_pending.pop_front();
        }
        if self.record.stop_requested && !self.busy && self.record.manual_pending.is_empty() {
            self.record.stop_requested = false;
            self.send(ble::Work::StopRecording);
        }
    }
    fn connect_ui(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(
                    !self.busy && self.connected.is_none(),
                    egui::Button::new("Scan EC5 devices"),
                )
                .clicked()
            {
                self.send(ble::Work::Scan);
            }
            if self.busy {
                ui.spinner();
            }
            if let Some(identity) = &self.connected {
                ui.label(format!("Connected · {identity}"));
            }
        });
        if self.connected.is_none() {
            for device in &self.devices {
                ui.radio_value(&mut self.selected, device.key.clone(), &device.name);
            }
            if ui
                .add_enabled(
                    !self.busy && !self.selected.is_empty(),
                    egui::Button::new("Connect"),
                )
                .clicked()
            {
                self.send(ble::Work::Connect(self.selected.clone()));
            }
        } else if ui.button("Disconnect").clicked() {
            self.send(ble::Work::Disconnect);
        }
    }
    fn angle_ui(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            ui.label(format!(
                "Encoder {:.1}° · target {:.1}°",
                self.state.measured, self.target
            ));
            ui.label(if self.state.holding {
                if self.runtime.recovering {
                    "Returning to range"
                } else {
                    "Holding"
                }
            } else if self.runtime.mode == protocol::Mode::Auto {
                "Auto active"
            } else {
                "Stopped"
            });
            if self.state.fault {
                ui.colored_label(egui::Color32::LIGHT_RED, "Motor fault");
            }
            if ui.button("Stop").clicked() {
                self.send(ble::Work::Command(7, vec![]));
            }
        });
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(
                    !self.busy && self.runtime.mode == protocol::Mode::Stopped,
                    egui::Button::new("Calibrate 0°"),
                )
                .clicked()
            {
                self.send(ble::Work::Command(1, vec![]));
            }
            if ui
                .add_enabled(
                    !self.busy
                        && self.state.calibrated
                        && self.runtime.mode == protocol::Mode::Stopped
                        && self.state.bluetooth
                        && !self.state.fault,
                    egui::Button::new("Enable hold"),
                )
                .clicked()
            {
                self.send(ble::Work::Command(6, vec![1]));
            }
        });
        egui::CollapsingHeader::new("Angle settings").show(ui, |ui| {
            ui.add_enabled_ui(
                self.runtime.mode == protocol::Mode::Stopped && !self.busy,
                |ui| {
                    ui.horizontal(|ui| {
                        ui.label("Response");
                        let name = if self.dynamics == [40., 720., 7200., 0.5] {
                            "Fast"
                        } else if self.dynamics == [2., 10., 30., 1.] {
                            "Gentle"
                        } else {
                            "Custom"
                        };
                        egui::ComboBox::from_id_salt("response_preset")
                            .selected_text(name)
                            .show_ui(ui, |ui| {
                                ui.selectable_value(
                                    &mut self.dynamics,
                                    [40., 720., 7200., 0.5],
                                    "Fast",
                                );
                                ui.selectable_value(
                                    &mut self.dynamics,
                                    [2., 10., 30., 1.],
                                    "Gentle",
                                );
                            });
                    });
                    egui::Grid::new("angle_settings")
                        .num_columns(2)
                        .show(ui, |ui| {
                            ui.label("Motor turns / elbow turn");
                            ui.add(
                                egui::DragValue::new(&mut self.ratio)
                                    .range(0.01..=1000.)
                                    .speed(0.01),
                            );
                            ui.end_row();
                            ui.label("Direction");
                            ui.horizontal(|ui| {
                                ui.radio_value(&mut self.direction, 1, "+");
                                ui.radio_value(&mut self.direction, -1, "−");
                            });
                            ui.end_row();
                            for (i, label) in [
                                "Position gain (1/s)",
                                "Speed limit (°/s)",
                                "Acceleration (°/s²)",
                                "Deadband (°)",
                            ]
                            .iter()
                            .enumerate()
                            {
                                ui.label(*label);
                                ui.add(egui::DragValue::new(&mut self.dynamics[i]).speed(0.1));
                                ui.end_row();
                            }
                        });
                    if ui.button("Apply angle settings").clicked() {
                        self.send(ble::Work::Configure {
                            ratio: self.ratio,
                            direction: self.direction,
                            minimum: 0.,
                            maximum: 120.,
                            dynamics: self.dynamics,
                        });
                    }
                },
            );
        });
        if !self.state.calibrated {
            ui.label("Calibrate 0°, then enable hold to drag.");
        } else if !self.state.holding {
            ui.label("Enable hold to drag the forearm or rotation handle.");
        }
        let size = ui.available_size().min_elem().clamp(100., 1024.);
        if let Some(model) = &self.model {
            // Never animate the requested target as if the motor had reached it.
            model.draw(self.state.measured);
            let response = ui.add(
                egui::Image::new((model.texture, egui::vec2(size, size)))
                    .sense(egui::Sense::drag()),
            );
            let geometry = &model.geometry;
            let enabled = self.state.holding
                && self.state.bluetooth
                && !self.state.fault
                && !self.busy
                && self.runtime.mode == protocol::Mode::Angle
                && !self.runtime.recovering;
            let painter = ui.painter().with_clip_rect(response.rect);
            draw_angle_dial(
                &painter,
                geometry,
                response.rect,
                self.state.measured,
                self.target,
                [0., 120.],
                enabled,
            );
            let pointer = response.hover_pos();
            let hovered =
                pointer.and_then(|p| geometry.pick(p, response.rect, self.state.measured));
            let on_handle = |p: egui::Pos2| {
                p.distance(geometry.handle_position(self.target, response.rect)) <= 24.
                    || p.distance(geometry.handle_position(self.state.measured, response.rect))
                        <= 24.
            };
            let interactive =
                pointer.is_some_and(on_handle) || hovered.is_some_and(|point| point.moving);
            if response.hovered() {
                ui.ctx().set_cursor_icon(if !enabled {
                    egui::CursorIcon::NotAllowed
                } else if self.drag_start.is_some() {
                    egui::CursorIcon::Grabbing
                } else if interactive {
                    egui::CursorIcon::Grab
                } else {
                    egui::CursorIcon::Crosshair
                });
            }
            if !enabled {
                self.drag_start = None;
            } else if response.drag_started_by(egui::PointerButton::Primary)
                && let Some(origin) = ui.input(|input| input.pointer.press_origin())
            {
                self.drag_marker = geometry
                    .pick(origin, response.rect, self.state.measured)
                    .filter(|point| point.moving);
                // Point the forearm toward the cursor's intersection with its
                // rotation plane, including drags that start in empty space.
                self.drag_start = Some((geometry.handle(), self.state.measured));
            }
            if let Some((point, reference)) = self.drag_start {
                if let Some(position) = response.interact_pointer_pos()
                    && let Some(target) =
                        geometry.target_at_pointer(point, position, response.rect, reference)
                {
                    self.target = target.clamp(0., 120.);
                    if self.last_target.elapsed() >= Duration::from_millis(50) {
                        self.ble.target(self.target);
                        self.last_target = Instant::now();
                    }
                }
                let marker = geometry.project(
                    geometry.world_point(self.drag_marker.unwrap_or(point), self.state.measured),
                    response.rect,
                );
                painter.circle_filled(marker, 7., egui::Color32::LIGHT_GREEN);
                painter.circle_stroke(marker, 9., egui::Stroke::new(2_f32, egui::Color32::WHITE));
            } else if let Some(point) = hovered {
                let marker = geometry.project(
                    geometry.world_point(point, self.state.measured),
                    response.rect,
                );
                let color = if point.moving {
                    egui::Color32::LIGHT_GREEN
                } else {
                    egui::Color32::LIGHT_GRAY
                };
                painter.circle_filled(marker, 5., color);
                painter.circle_stroke(marker, 7., egui::Stroke::new(1.5_f32, egui::Color32::WHITE));
            }
            if response.drag_stopped_by(egui::PointerButton::Primary) {
                if self.drag_start.is_some() && enabled {
                    self.ble.target(self.target);
                }
                self.drag_start = None;
            }
        }
    }
}
fn draw_angle_dial(
    painter: &egui::Painter,
    geometry: &interaction::Geometry,
    rect: egui::Rect,
    measured: f32,
    target: f32,
    limits: [f32; 2],
    enabled: bool,
) {
    let center = geometry.dial_center(rect);
    let points: Vec<_> = (0..=96)
        .map(|i| {
            geometry.handle_position(limits[0] + (limits[1] - limits[0]) * i as f32 / 96., rect)
        })
        .collect();
    painter.add(egui::Shape::line(
        points,
        egui::Stroke::new(3_f32, egui::Color32::GRAY),
    ));
    let actual = geometry.handle_position(measured, rect);
    let requested = geometry.handle_position(target, rect);
    let cyan = egui::Color32::from_rgb(85, 205, 255);
    let yellow = if enabled {
        egui::Color32::from_rgb(255, 205, 75)
    } else {
        egui::Color32::GRAY
    };
    painter.line_segment([center, actual], egui::Stroke::new(3_f32, cyan));
    painter.circle_filled(actual, 7., cyan);
    painter.line_segment([center, requested], egui::Stroke::new(1.5, yellow));
    painter.circle_stroke(requested, 12., egui::Stroke::new(3_f32, yellow));
    painter.circle_filled(center, 5., cyan);
    painter.text(
        center + egui::vec2(14., -22.),
        egui::Align2::LEFT_BOTTOM,
        format!("{measured:.1}°"),
        egui::FontId::proportional(20.),
        cyan,
    );
}

impl eframe::App for App {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        self.events();
        egui::TopBottomPanel::top("pages").show(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                for (page, title) in [
                    (Page::Connect, "Connect"),
                    (Page::Config, "Config"),
                    (Page::Angle, "Angle Control"),
                    (Page::Auto, "Auto"),
                    (Page::Signals, "Signals"),
                    (Page::Record, "Record"),
                ] {
                    if ui
                        .add_enabled(
                            page == Page::Connect
                                || (page == Page::Record
                                    && (self.connected.is_some() || self.record.has_data()))
                                || (self.connected.is_some()
                                    && !self.record.locked()
                                    && !self.runtime.recording),
                            egui::Button::new(title).selected(self.page == page),
                        )
                        .clicked()
                    {
                        self.page = page;
                    }
                }
            });
        });
        let needs_catalog = matches!(self.page, Page::Config | Page::Auto | Page::Record)
            || (self.page == Page::Signals && self.runtime.mode == protocol::Mode::Stopped);
        if self.connected.is_some() && needs_catalog && !self.busy && !self.catalog_requested {
            self.catalog_requested = true;
            self.send(ble::Work::ListProfiles);
        }
        egui::CentralPanel::default().show(ctx, |ui| {
            if !self.error.is_empty() {
                ui.horizontal_wrapped(|ui| {
                    ui.colored_label(egui::Color32::LIGHT_RED, &self.error);
                    if ui.small_button("Dismiss").clicked() {
                        self.error.clear();
                    }
                });
            }
            egui::ScrollArea::vertical().show(ui, |ui| match self.page {
                Page::Connect => self.connect_ui(ui),
                Page::Config => self.config_ui(ui),
                Page::Angle => self.angle_ui(ui),
                Page::Auto => self.auto_ui(ui),
                Page::Signals => self.signals_ui(ui),
                Page::Record => self.record_ui(ui),
            });
        });
        ctx.request_repaint_after(Duration::from_millis(33));
    }
}
pub fn run() -> eframe::Result {
    let mut options = eframe::NativeOptions {
        renderer: eframe::Renderer::Wgpu,
        viewport: egui::ViewportBuilder::default().with_inner_size([720., 1000.]),
        ..Default::default()
    };
    if let eframe::egui_wgpu::WgpuSetup::CreateNew(setup) = &mut options.wgpu_options.wgpu_setup {
        #[cfg(target_os = "windows")]
        {
            setup.instance_descriptor.backends = eframe::wgpu::Backends::DX12;
        }
        #[cfg(any(target_os = "ios", target_os = "macos"))]
        {
            setup.instance_descriptor.backends = eframe::wgpu::Backends::METAL;
        }
    }
    eframe::run_native(
        "BrachiFlex",
        options,
        Box::new(|context| Ok(Box::new(App::new(context)))),
    )
}
// Called by the tiny iOS executable on the main thread. winit owns UIApplication.
#[unsafe(no_mangle)]
pub extern "C" fn brachiflex_main() -> i32 {
    match std::panic::catch_unwind(run) {
        Ok(Ok(())) => 0,
        Ok(Err(error)) => {
            eprintln!("BrachiFlex: {error}");
            1
        }
        Err(_) => 1,
    }
}

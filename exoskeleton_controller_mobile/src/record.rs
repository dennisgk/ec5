use crate::{
    App,
    ble::Work,
    protocol::Mode,
    signals::{Batch, Samples},
};
use eframe::egui;
use egui_plot::{Legend, Line, Plot, PlotPoints};
use std::{collections::VecDeque, path::PathBuf, time::Instant};

const HISTORY: usize = 16384;
const COLORS: [egui::Color32; 3] = [
    egui::Color32::LIGHT_BLUE,
    egui::Color32::LIGHT_GREEN,
    egui::Color32::GOLD,
];

pub struct ManualPending {
    pub id: u32,
    pub step: i8,
    pub host_elapsed_us: u64,
}

pub struct Recording {
    pub slot: u8,
    pub id: u32,
    pub running: bool,
    pub pending: bool,
    pub confirmed: bool,
    pub stop_requested: bool,
    pub manual_pending: VecDeque<ManualPending>,
    focus_input: bool,
    epoch: Option<u16>,
    start_device_us: u64,
    started: Option<Instant>,
    latest_emg: f64,
    preview: [VecDeque<[f64; 2]>; 3],
    pub text: String,
    pub value: f32,
    pub autoscroll_x: bool,
    pub autoscroll_y: bool,
    pub window: f64,
    pub folder: String,
    pub status: String,
    generation: u64,
}

impl Default for Recording {
    fn default() -> Self {
        let home = std::env::var_os("USERPROFILE").or_else(|| std::env::var_os("HOME"));
        let folder = home
            .map_or_else(|| PathBuf::from("."), PathBuf::from)
            .join("Documents")
            .join("BrachiFlex Recordings");
        Self {
            slot: 0,
            id: 0,
            running: false,
            pending: false,
            confirmed: false,
            stop_requested: false,
            manual_pending: VecDeque::new(),
            focus_input: false,
            epoch: None,
            start_device_us: 0,
            started: None,
            latest_emg: 0.,
            preview: Default::default(),
            text: String::new(),
            value: 0.,
            autoscroll_x: true,
            autoscroll_y: true,
            window: 10.,
            folder: folder.to_string_lossy().into_owned(),
            status: String::new(),
            generation: 0,
        }
    }
}

pub fn manual_value(text: &str) -> Option<f32> {
    let bytes = text.as_bytes();
    (bytes.len() == 1 && (b'1'..=b'9').contains(&bytes[0]))
        .then(|| (f32::from(bytes[0] - b'1') - 4.) / 4.)
}

impl Recording {
    pub fn has_data(&self) -> bool {
        self.id != 0
    }
    pub fn epoch_matches(&self, epoch: u16) -> bool {
        self.epoch == Some(epoch)
    }
    pub fn locked(&self) -> bool {
        self.running || self.pending
    }

    pub fn begin(&mut self, epoch: u16, device_us: u64, id: u32) {
        self.preview.iter_mut().for_each(VecDeque::clear);
        self.preview[2].push_back([0., 0.]);
        self.id = id;
        self.epoch = Some(epoch);
        self.start_device_us = device_us;
        self.started = Some(Instant::now());
        self.latest_emg = 0.;
        self.running = true;
        self.pending = false;
        self.confirmed = false;
        self.focus_input = true;
        self.stop_requested = false;
        self.manual_pending.clear();
        self.text.clear();
        self.value = 0.;
        self.status = format!("Recording to SD: /records/{id:08x}.bin");
        self.generation = self.generation.wrapping_add(1);
    }

    pub fn finish(&mut self, reason: &str) {
        self.running = false;
        self.pending = false;
        self.stop_requested = false;
        self.status = if self.manual_pending.is_empty() {
            reason.into()
        } else {
            format!(
                "{reason} {} manual inputs were not sent.",
                self.manual_pending.len()
            )
        };
        self.manual_pending.clear();
    }

    pub fn push_preview(&mut self, batch: &Batch) {
        if self.epoch != Some(batch.epoch) || batch.kind != 0 || batch.board > 1 {
            return;
        }
        let Samples::Time(points) = &batch.samples else {
            return;
        };
        let origin = (self.start_device_us / 1000) as u32;
        let history = &mut self.preview[batch.board];
        for p in points {
            let x = f64::from(p.milliseconds.wrapping_sub(origin) as i32) / 1000.;
            if x < 0. || history.back().is_some_and(|last| x <= last[0]) {
                continue;
            }
            history.push_back([x, f64::from(p.value)]);
            self.latest_emg = self.latest_emg.max(x);
            if history.len() > HISTORY {
                history.pop_front();
            }
        }
    }

    pub fn manual_ack(&mut self, id: u32, step: i8, time: u64) {
        if id != self.id || time < self.start_device_us {
            return;
        }
        let history = &mut self.preview[2];
        let x = (time - self.start_device_us) as f64 / 1e6;
        history.push_back([x, f64::from(step) / 4.]);
        if history.len() > HISTORY {
            history.pop_front();
        }
    }

    fn input(&mut self) {
        let host_elapsed_us = self.started.map_or(0, |t| t.elapsed().as_micros() as u64);
        for digit in std::mem::take(&mut self.text).chars() {
            if let Some(value) = manual_value(&digit.to_string()) {
                self.value = value;
                self.manual_pending.push_back(ManualPending {
                    id: self.id,
                    step: (value * 4.) as i8,
                    host_elapsed_us,
                });
            }
        }
    }

    fn manual_points(&self, left: f64, right: f64) -> Vec<[f64; 2]> {
        let end = right.min(self.latest_emg);
        if end < left {
            return Vec::new();
        }
        let mut points = Vec::new();
        let mut value = 0.;
        for p in &self.preview[2] {
            if p[0] > end {
                break;
            }
            if p[0] > left {
                if points.is_empty() {
                    points.push([left, value]);
                }
                points.push([p[0], value]);
                points.push(*p);
            }
            value = p[1];
        }
        if points.is_empty() {
            points.push([left, value]);
        }
        points.push([end, value]);
        points
    }

    fn plot(&self, ui: &mut egui::Ui) {
        // The live plot follows acquisition timestamps. A host stopwatch or a
        // newly acknowledged manual event must never run ahead of the EMG data.
        let right = self.latest_emg.max(self.window);
        let window_id = ui.id().with(("record_window", self.generation));
        let previous_window = ui.data_mut(|data| {
            let previous = data.get_temp::<f64>(window_id);
            data.insert_temp(window_id, self.window);
            previous
        });
        Plot::new(("record_preview", self.generation))
            .height(330.)
            .legend(Legend::default())
            .x_axis_label("Seconds")
            .y_axis_label("EMG (mV) / Manual (-1 to 1)")
            .allow_drag(egui::Vec2b::new(!self.autoscroll_x, !self.autoscroll_y))
            .auto_bounds(egui::Vec2b::FALSE)
            .show(ui, |plot| {
                if self.autoscroll_x || previous_window.is_none() {
                    plot.set_plot_bounds_x((right - self.window)..=right);
                } else if previous_window != Some(self.window) {
                    let center = plot.plot_bounds().center().x;
                    plot.set_plot_bounds_x(
                        (center - self.window / 2.)..=(center + self.window / 2.),
                    );
                }
                let bounds = plot.plot_bounds();
                let (left, end) = (bounds.min()[0], bounds.max()[0]);
                let mut min = f64::INFINITY;
                let mut max = f64::NEG_INFINITY;
                for (stream, history) in self.preview[..2].iter().enumerate() {
                    let label = ["EMG 0", "EMG 1", "Manual"][stream];
                    let mut data = Vec::<[f64; 2]>::new();
                    let mut previous = None::<[f64; 2]>;
                    let mut segment = 0;
                    for p in history {
                        if p[0] < left {
                            previous = Some(*p);
                            continue;
                        }
                        if p[0] > end {
                            break;
                        }
                        if let Some(last) = previous
                            && p[0] - last[0] > 0.12
                            && !data.is_empty()
                        {
                            plot.line(
                                Line::new(label, PlotPoints::from(std::mem::take(&mut data)))
                                    .id(egui::Id::new(("rec", stream, segment)))
                                    .color(COLORS[stream]),
                            );
                            segment += 1;
                        }
                        data.push(*p);
                        previous = Some(*p);
                        min = min.min(p[1]);
                        max = max.max(p[1]);
                    }
                    plot.line(
                        Line::new(label, PlotPoints::from(data))
                            .id(egui::Id::new(("rec", stream, segment)))
                            .color(COLORS[stream]),
                    );
                }
                let manual = self.manual_points(left, end);
                for p in &manual {
                    min = min.min(p[1]);
                    max = max.max(p[1]);
                }
                plot.line(Line::new("Manual", PlotPoints::from(manual)).color(COLORS[2]));
                if self.autoscroll_y && min.is_finite() {
                    let pad = ((max - min) * 0.05).max(0.05);
                    plot.set_plot_bounds_y((min - pad)..=(max + pad));
                }
            });
    }
}

impl App {
    pub fn record_epoch_matches(&self, epoch: u16) -> bool {
        self.record.epoch_matches(epoch)
    }

    pub fn record_ui(&mut self, ui: &mut egui::Ui) {
        ui.heading("Record");
        ui.label(
            "Read only: records both raw EMGs and manual input to SD. Motor output is inhibited.",
        );
        ui.add_enabled_ui(!self.record.locked(), |ui| {
            egui::ComboBox::from_id_salt("record_type")
                .selected_text("Double EMG Raw Profile")
                .show_ui(ui, |ui| {
                    ui.label("Double EMG Raw Profile");
                });
            let chosen = self
                .profiles
                .iter()
                .find(|p| p.slot == self.record.slot && p.double && p.detector == 0);
            egui::ComboBox::from_id_salt("record_profile")
                .selected_text(chosen.map_or("Select Double EMG profile", |p| p.name.as_str()))
                .show_ui(ui, |ui| {
                    for p in self.profiles.iter().filter(|p| p.double && p.detector == 0) {
                        ui.selectable_value(&mut self.record.slot, p.slot, &p.name);
                    }
                });
            egui::ComboBox::from_id_salt("respond_type")
                .selected_text("Manual Box 1-9")
                .show_ui(ui, |ui| {
                    ui.label("Manual Box 1-9");
                });
        });
        let blocked = self.runtime.mode != Mode::Stopped
            || (self.runtime.mask != 0 && !self.runtime.recording);
        if blocked {
            ui.label("Stop Auto / Angle Control and disable Signals streaming before recording.");
        }
        ui.horizontal_wrapped(|ui| {
            let profile = self
                .profiles
                .iter()
                .find(|p| p.slot == self.record.slot && p.double && p.detector == 0)
                .cloned();
            if ui
                .add_enabled(
                    !self.busy
                        && !self.record.locked()
                        && !self.runtime.recording
                        && !blocked
                        && self.state.bluetooth
                        && profile.is_some(),
                    egui::Button::new("Start"),
                )
                .clicked()
                && let Some(p) = profile
            {
                self.record.pending = true;
                self.send(Work::StartRecording(p.slot, p.revision));
                if !self.busy {
                    self.record.pending = false;
                }
            }
            if ui
                .add_enabled(
                    !self.busy
                        && !self.record.stop_requested
                        && (self.record.running || self.runtime.recording),
                    egui::Button::new("Stop"),
                )
                .clicked()
            {
                self.record.stop_requested = true;
            }
            let idle = !self.busy
                && !self.record.locked()
                && !self.runtime.recording
                && self.connected.is_some();
            if ui
                .add_enabled(
                    idle && self.record.has_data(),
                    egui::Button::new("Save data"),
                )
                .clicked()
            {
                self.record.pending = true;
                self.send(Work::DownloadRecording(
                    self.record.id,
                    self.record.folder.clone(),
                ));
                if !self.busy {
                    self.record.pending = false;
                }
            }
            if ui
                .add_enabled(idle, egui::Button::new("Load latest SD recording"))
                .clicked()
            {
                self.send(Work::FindRecording);
            }
        });
        if self.record.running {
            ui.add_enabled_ui(!self.record.stop_requested, |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.label("Manual 1–9");
                    let input = ui.add(
                        egui::TextEdit::singleline(&mut self.record.text)
                            .desired_width(100.)
                            .hint_text("Type 1–9"),
                    );
                    if self.record.focus_input {
                        input.request_focus();
                        self.record.focus_input = false;
                    }
                    if input.changed() {
                        self.record.input();
                    }
                    ui.label(format!("Current: {:+.2}", self.record.value));
                });
            });
            ui.label("1 = −1 extension · 5 = 0 · 9 = +1 contraction");
        }
        ui.horizontal_wrapped(|ui| {
            ui.checkbox(&mut self.record.autoscroll_x, "Autoscroll X");
            ui.checkbox(&mut self.record.autoscroll_y, "Autoscroll Y");
            ui.label("X window (s)");
            ui.add(
                egui::DragValue::new(&mut self.record.window)
                    .range(0.1..=120.)
                    .speed(0.1),
            );
        });
        ui.label("Reduced BLE preview; full-rate data is written continuously to SD.");
        if self.runtime.recording_error {
            ui.colored_label(
                egui::Color32::LIGHT_RED,
                "SD recording failed. Check the card; retrieve the recording after Stop.",
            );
        }
        if self.runtime.recording_gaps {
            ui.colored_label(
                egui::Color32::YELLOW,
                "SD could not keep up: some events were not recorded. The file reports this loss.",
            );
        }
        self.record.plot(ui);
        ui.label("Download folder");
        ui.text_edit_singleline(&mut self.record.folder);
        #[cfg(target_os = "ios")]
        ui.label("Downloaded recordings appear in Files → On My iPhone → BrachiFlex.");
        if !self.record.status.is_empty() {
            ui.label(&self.record.status);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn preview(epoch: u16, board: u8, time_ms: u32) -> Batch {
        let mut packet = vec![1, board << 3];
        packet.extend(epoch.to_le_bytes());
        packet.extend([0, 0, 0, 0, 11, 0]);
        packet.push(1);
        packet.extend(time_ms.to_le_bytes());
        packet.extend([0, 0]);
        packet.extend(0.1f32.to_le_bytes());
        crate::signals::Assembly::default().push(&packet).unwrap()
    }

    #[test]
    fn delayed_start_and_manual_acks_cannot_move_plot_ahead_of_acquisition() {
        let mut record = Recording::default();
        record.begin(7, 1_000_000, 42);
        // Simulate a host stopwatch already four seconds ahead of the samples.
        record.started = Some(Instant::now() - std::time::Duration::from_secs(4));
        record.push_preview(&preview(7, 0, 1250));
        record.push_preview(&preview(7, 1, 1248));
        record.manual_ack(42, -3, 1_200_000);
        record.manual_ack(42, 4, 1_500_000); // Preview has not caught up to this event.
        assert_eq!(record.latest_emg, 0.25);
        let points = record.manual_points(0., 10.);
        assert_eq!(points.last(), Some(&[0.25, -0.75]));
        assert!(points.iter().all(|p| p[0] <= record.latest_emg));
        record.push_preview(&preview(7, 0, 1600));
        assert_eq!(record.manual_points(0., 10.).last(), Some(&[0.6, 1.]));
        assert!(record.manual_points(10., 20.).is_empty());
        record.finish("Stopped");
        assert_eq!(record.latest_emg, 0.6);
    }

    #[test]
    fn manual_and_emg_use_same_origin_across_preview_millisecond_wrap() {
        let start_ms = u32::MAX - 10;
        let start_us = u64::from(start_ms) * 1000;
        let mut record = Recording::default();
        record.begin(7, start_us, 42);
        record.push_preview(&preview(7, 0, 20));
        record.manual_ack(42, 1, start_us + 31000);
        assert_eq!(record.preview[0].back().unwrap()[0], 0.031);
        assert_eq!(record.preview[2].back().unwrap()[0], 0.031);
    }
    #[test]
    fn digits_clear_immediately_and_queue_each_change_for_sd() {
        let mut record = Recording::default();
        record.begin(7, 1_000_000, 42);
        assert_eq!(record.value, 0.);
        for (text, value) in [
            ("1", -1.),
            ("2", -0.75),
            ("3", -0.5),
            ("4", -0.25),
            ("5", 0.),
            ("6", 0.25),
            ("7", 0.5),
            ("8", 0.75),
            ("9", 1.),
        ] {
            record.text = text.into();
            record.input();
            assert_eq!(record.value, value);
            assert!(record.text.is_empty());
            assert_eq!(record.manual_pending.back().unwrap().id, 42);
            assert_eq!(
                record.manual_pending.back().unwrap().step,
                (value * 4.) as i8
            );
        }
        assert_eq!(record.manual_pending.len(), 9);
        assert_eq!(manual_value("0"), None);
        record.manual_ack(42, -3, 1_001_234);
        assert_eq!(record.preview[2].back(), Some(&[0.001234, -0.75]));
        record.finish("Disconnected; recording remains on SD.");
        assert!(record.has_data());
        assert!(!record.locked());
    }
}

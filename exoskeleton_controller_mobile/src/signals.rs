use eframe::egui;
use egui_plot::{Line, Plot, PlotPoints};
use std::collections::VecDeque;

const FFT_BINS: usize = 129;
const FFT_BYTES: usize = 17 + 4 * FFT_BINS;
pub const LABELS: [&str; 6] = [
    "Plot Raw EMG",
    "Plot Filtered EMG",
    "Plot Integration",
    "Plot Fourier",
    "Plot Detection",
    "Plot Encoder",
];

#[derive(Clone, Copy)]
pub struct Point {
    milliseconds: u32,
    value: f32,
    velocity: f32,
    detected: bool,
}

pub enum Samples {
    Time(Vec<Point>),
    Spectrum(Vec<Option<f32>>),
}

pub struct Batch {
    pub kind: u8,
    pub epoch: u16,
    pub samples: Samples,
}

#[derive(Default)]
pub struct Assembly {
    bytes: Vec<u8>,
    generation: u16,
    id: u16,
    kind: u8,
    total: usize,
}

impl Assembly {
    pub fn push(&mut self, packet: &[u8]) -> Option<Batch> {
        if packet.len() < 11 || packet[0] != 1 || packet[1] > 5 {
            self.bytes.clear();
            return None;
        }
        let word = |offset| u16::from_le_bytes([packet[offset], packet[offset + 1]]);
        let (kind, generation, id) = (packet[1], word(2), word(4));
        let (offset, total) = (word(6) as usize, word(8) as usize);
        let data = &packet[10..];
        if total > FFT_BYTES || offset + data.len() > total {
            self.bytes.clear();
            return None;
        }
        if offset == 0 {
            self.bytes.clear();
            self.generation = generation;
            self.id = id;
            self.kind = kind;
            self.total = total;
        }
        if (generation, id, kind, total, offset)
            != (
                self.generation,
                self.id,
                self.kind,
                self.total,
                self.bytes.len(),
            )
        {
            self.bytes.clear();
            return None;
        }
        self.bytes.extend_from_slice(data);
        if self.bytes.len() < total {
            return None;
        }
        let batch = decode(kind, generation, &self.bytes);
        self.bytes.clear();
        batch
    }
}

fn decode(kind: u8, epoch: u16, bytes: &[u8]) -> Option<Batch> {
    let read = |data: &[u8]| f32::from_le_bytes(data.try_into().unwrap());
    let samples = if kind == 3 {
        if bytes.len() != FFT_BYTES {
            return None;
        }
        let mut bins = Vec::with_capacity(FFT_BINS);
        for (n, raw) in bytes[17..].chunks_exact(4).enumerate() {
            let value = read(raw);
            if !value.is_finite() || value < 0. {
                return None;
            }
            bins.push((bytes[n / 8] & (1 << (n % 8)) == 0).then_some(value));
        }
        Samples::Spectrum(bins)
    } else {
        let size = if kind == 4 { 11 } else { 6 };
        if bytes.len() < 5
            || !(1..=16).contains(&bytes[0])
            || bytes.len() != 5 + size * bytes[0] as usize
        {
            return None;
        }
        let base = u32::from_le_bytes(bytes[1..5].try_into().unwrap());
        let mut points = Vec::with_capacity(bytes[0] as usize);
        for record in bytes[5..].chunks_exact(size) {
            let offset = u16::from_le_bytes([record[0], record[1]]);
            let value = read(&record[2..6]);
            let velocity = if kind == 4 { read(&record[6..10]) } else { 0. };
            if !value.is_finite() || !velocity.is_finite() || (kind == 4 && record[10] > 1) {
                return None;
            }
            points.push(Point {
                milliseconds: base.wrapping_add(u32::from(offset)),
                value,
                velocity,
                detected: kind == 4 && record[10] != 0,
            });
        }
        Samples::Time(points)
    };
    Some(Batch {
        kind,
        epoch,
        samples,
    })
}

pub struct Graphs {
    pub autoscroll: bool,
    pub autofit: bool,
    pub window: f64,
    time: [VecDeque<Point>; 6],
    spectrum: Vec<Option<f32>>,
    start: Option<u32>,
    latest: f64,
    generation: u64,
}

impl Default for Graphs {
    fn default() -> Self {
        Self {
            autoscroll: true,
            autofit: true,
            window: 1.5,
            time: Default::default(),
            spectrum: Vec::new(),
            start: None,
            latest: 0.,
            generation: 0,
        }
    }
}

impl Graphs {
    pub fn clear(&mut self) {
        self.time.iter_mut().for_each(VecDeque::clear);
        self.spectrum.clear();
        self.start = None;
        self.latest = 0.;
        self.generation = self.generation.wrapping_add(1);
    }

    pub fn push(&mut self, batch: Batch) {
        match batch.samples {
            Samples::Time(points) => {
                let history = &mut self.time[batch.kind as usize];
                for p in points {
                    let origin = *self.start.get_or_insert(p.milliseconds);
                    let seconds = relative_time(p.milliseconds, origin);
                    if history
                        .back()
                        .is_some_and(|last| seconds <= relative_time(last.milliseconds, origin))
                    {
                        continue;
                    }
                    self.latest = self.latest.max(seconds);
                    history.push_back(p);
                    if history.len() > 8192 {
                        history.pop_front();
                    }
                }
            }
            Samples::Spectrum(spectrum) => self.spectrum = spectrum,
        }
    }

    pub fn show(&self, ui: &mut egui::Ui, mask: u8) {
        let window = self.window.clamp(0.1, 30.);
        let right = self.latest.max(window);
        for (kind, unit) in [
            "mV",
            "mV after filters",
            "mV·s",
            "mV²/Hz",
            "Peak (mV²/Hz)",
            "rad",
        ]
        .into_iter()
        .enumerate()
        {
            if mask & (1 << kind) == 0 {
                continue;
            }
            ui.heading(LABELS[kind].trim_start_matches("Plot "));
            if kind == 3 {
                let mut segments = vec![Vec::new()];
                for (bin, value) in self.spectrum.iter().enumerate() {
                    if let Some(value) = value {
                        segments
                            .last_mut()
                            .unwrap()
                            .push([bin as f64 * 1000. / 256., f64::from(*value)]);
                    } else if !segments.last().unwrap().is_empty() {
                        segments.push(Vec::new());
                    }
                }
                Plot::new(("mobile_spectrum", self.generation))
                    .height(195.)
                    .x_axis_label("Hz")
                    .y_axis_label(unit)
                    .include_x(0.)
                    .include_x(500.)
                    .auto_bounds(egui::Vec2b::new(true, self.autofit))
                    .show(ui, |plot| {
                        for (index, segment) in segments.into_iter().enumerate() {
                            if !segment.is_empty() {
                                if segment.len() == 1 {
                                    plot.points(
                                        egui_plot::Points::new(
                                            format!("PSD {index}"),
                                            PlotPoints::from(segment),
                                        )
                                        .color(egui::Color32::LIGHT_BLUE),
                                    );
                                } else {
                                    plot.line(
                                        Line::new(
                                            format!("PSD {index}"),
                                            PlotPoints::from(segment),
                                        )
                                        .color(egui::Color32::LIGHT_BLUE),
                                    );
                                }
                            }
                        }
                    });
                continue;
            }
            let history = &self.time[kind];
            if kind == 4
                && let Some(p) = history.back()
            {
                ui.label(format!(
                    "{} · peak {:.6} · mapped {:+.1} rad/s",
                    if p.detected {
                        "Detected"
                    } else {
                        "Below threshold"
                    },
                    p.value,
                    p.velocity
                ));
            }
            self.time_plot(ui, kind, unit, right, window, false);
            if kind == 4 {
                self.time_plot(ui, kind, "Mapped velocity (rad/s)", right, window, true);
            }
        }
    }

    fn time_plot(
        &self,
        ui: &mut egui::Ui,
        kind: usize,
        unit: &str,
        right: f64,
        window: f64,
        velocity: bool,
    ) {
        let origin = self.start.unwrap_or(0);
        let history = &self.time[kind];
        let plot_id = ("mobile_time", self.generation, kind, velocity);
        let window_id = ui.id().with(plot_id).with("window");
        let previous_window = ui.data(|data| data.get_temp::<f64>(window_id));
        if !history.is_empty() {
            ui.data_mut(|data| data.insert_temp(window_id, window));
        }
        Plot::new(plot_id)
            .height(190.)
            .x_axis_label("Seconds")
            .y_axis_label(unit)
            .allow_drag(egui::Vec2b::new(!self.autoscroll, !self.autofit))
            .allow_zoom(egui::Vec2b::new(false, !self.autofit))
            .auto_bounds(egui::Vec2b::FALSE)
            .show(ui, |plot| {
                let old = plot.plot_bounds();
                let x = if self.autoscroll || previous_window.is_none() {
                    [right - window, right]
                } else if previous_window == Some(window) {
                    [old.min()[0], old.max()[0]]
                } else {
                    [old.center().x - window / 2., old.center().x + window / 2.]
                };
                if self.autoscroll || previous_window != Some(window) {
                    plot.set_plot_bounds_x(x[0]..=x[1]);
                }
                let mut min = f64::INFINITY;
                let mut max = f64::NEG_INFINITY;
                let mut segments = vec![Vec::new()];
                let mut previous = None;
                for p in history {
                    let t = relative_time(p.milliseconds, origin);
                    let y = f64::from(if velocity { p.velocity } else { p.value });
                    if (x[0]..=x[1]).contains(&t) {
                        min = min.min(y);
                        max = max.max(y);
                    }
                    let gap = if kind == 4 { 0.6 } else { 0.12 };
                    if t < x[0] - gap || t > x[1] + gap {
                        continue;
                    }
                    if previous.is_some_and(|old| t - old > gap) {
                        segments.push(Vec::new());
                    }
                    segments.last_mut().unwrap().push([t, y]);
                    previous = Some(t);
                }
                if (self.autofit || previous_window.is_none()) && min.is_finite() {
                    let pad = ((max - min) * 0.05).max(0.000001);
                    plot.set_plot_bounds_y((min - pad)..=(max + pad));
                }
                for (index, data) in segments.into_iter().enumerate() {
                    let points = PlotPoints::from(data);
                    let color = if velocity {
                        egui::Color32::GOLD
                    } else {
                        egui::Color32::LIGHT_BLUE
                    };
                    plot.line(Line::new(format!("{unit} {index}"), points).color(color));
                }
            });
    }
}

fn relative_time(milliseconds: u32, origin: u32) -> f64 {
    f64::from(milliseconds.wrapping_sub(origin) as i32) / 1000.
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn interrupted_notification_drops_batch_and_next_batch_recovers() {
        let mut receiver = Assembly::default();
        let header = [1, 5, 3, 0, 9, 0, 0, 0, 11, 0];
        let data = [1, 0, 0, 0, 0, 0, 0, 0, 0, 0x80, 0x3f];
        let first = [header.as_slice(), &data[..7]].concat();
        assert!(receiver.push(&first).is_none());
        let mut wrong = header;
        wrong[6] = 8;
        assert!(
            receiver
                .push(&[wrong.as_slice(), &data[8..]].concat())
                .is_none()
        );
        assert!(receiver.push(&first).is_none());
        let mut last = header;
        last[6] = 7;
        let batch = receiver
            .push(&[last.as_slice(), &data[7..]].concat())
            .unwrap();
        assert_eq!(batch.kind, 5);
        assert_eq!(batch.epoch, 3);
    }
}

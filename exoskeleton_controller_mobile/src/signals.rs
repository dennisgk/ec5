use eframe::egui;
use egui_plot::{Line, Plot, PlotPoints};
use std::collections::VecDeque;

const FFT_BINS: usize = 129;
const FFT_BYTES: usize = 17 + 4 * FFT_BINS;
const COLORS: [egui::Color32; 2] = [egui::Color32::LIGHT_BLUE, egui::Color32::LIGHT_GREEN];
const COMBINED: usize = 6;
pub const CONFIDENCE_MASK: u8 = 64;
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
    pub milliseconds: u32,
    pub value: f32,
    velocity: f32,
    detected: bool,
}

pub enum Samples {
    Time(Vec<Point>),
    Spectrum(Vec<Option<f32>>),
    Confidences(Vec<ConfidencePoint>),
}

pub struct ConfidencePoint {
    milliseconds: u32,
    probability: [f32; 3], // Extension, neutral, flexion; smoothed on the ESP32.
}

pub struct Batch {
    pub kind: u8,
    pub board: usize,
    pub epoch: u16,
    pub samples: Samples,
}

impl Batch {
    pub fn subscription_bit(&self) -> u8 {
        1 << if self.kind == 7 {
            6
        } else if self.kind as usize == COMBINED {
            4
        } else {
            self.kind
        }
    }
}

#[derive(Default)]
pub struct Assembly {
    bytes: Vec<u8>,
    generation: u16,
    id: u16,
    stream: u8,
    total: usize,
}

impl Assembly {
    pub fn push(&mut self, packet: &[u8]) -> Option<Batch> {
        if packet.len() < 11 || packet[0] != 1 || !matches!(packet[1], 0..=12) {
            self.bytes.clear();
            return None;
        }
        let word = |offset| u16::from_le_bytes([packet[offset], packet[offset + 1]]);
        let (stream, generation, id) = (packet[1], word(2), word(4));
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
            self.stream = stream;
            self.total = total;
        }
        if (generation, id, stream, total, offset)
            != (
                self.generation,
                self.id,
                self.stream,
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
        let batch = decode(stream, generation, &self.bytes);
        self.bytes.clear();
        batch
    }
}

fn decode(stream: u8, epoch: u16, bytes: &[u8]) -> Option<Batch> {
    let kind = stream & 7;
    let read = |data: &[u8]| f32::from_le_bytes(data.try_into().unwrap());
    let samples = if kind == 7 {
        if bytes.len() < 5
            || !(1..=16).contains(&bytes[0])
            || bytes.len() != 5 + 14 * bytes[0] as usize
        {
            return None;
        }
        let base = u32::from_le_bytes(bytes[1..5].try_into().unwrap());
        let mut points = Vec::with_capacity(bytes[0] as usize);
        for record in bytes[5..].chunks_exact(14) {
            let offset = u16::from_le_bytes([record[0], record[1]]);
            let probability = [
                read(&record[2..6]),
                read(&record[6..10]),
                read(&record[10..14]),
            ];
            if probability
                .iter()
                .any(|p| !p.is_finite() || !(0.0..=1.0).contains(p))
            {
                return None;
            }
            points.push(ConfidencePoint {
                milliseconds: base.wrapping_add(u32::from(offset)),
                probability,
            });
        }
        Samples::Confidences(points)
    } else if kind == 3 {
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
        board: usize::from(stream >> 3),
        epoch,
        samples,
    })
}

pub struct Graphs {
    pub autoscroll: bool,
    pub autofit: bool,
    pub window: f64,
    time: [[VecDeque<Point>; 2]; 7],
    spectrum: [Vec<Option<f32>>; 2],
    start: Option<u32>,
    latest: f64,
    generation: u64,
    confidences: VecDeque<ConfidencePoint>,
}

impl Default for Graphs {
    fn default() -> Self {
        Self {
            autoscroll: true,
            autofit: true,
            window: 1.5,
            time: Default::default(),
            spectrum: Default::default(),
            start: None,
            latest: 0.,
            generation: 0,
            confidences: VecDeque::new(),
        }
    }
}

impl Graphs {
    pub fn clear(&mut self) {
        self.time.iter_mut().flatten().for_each(VecDeque::clear);
        self.spectrum.iter_mut().for_each(Vec::clear);
        self.confidences.clear();
        self.start = None;
        self.latest = 0.;
        self.generation = self.generation.wrapping_add(1);
    }

    pub fn push(&mut self, batch: Batch) {
        match batch.samples {
            Samples::Time(points) => {
                let history = &mut self.time[batch.kind as usize][batch.board];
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
            Samples::Spectrum(spectrum) => self.spectrum[batch.board] = spectrum,
            Samples::Confidences(points) => {
                for point in points {
                    let origin = *self.start.get_or_insert(point.milliseconds);
                    let seconds = relative_time(point.milliseconds, origin);
                    if self
                        .confidences
                        .back()
                        .is_some_and(|last| seconds <= relative_time(last.milliseconds, origin))
                    {
                        continue;
                    }
                    self.latest = self.latest.max(seconds);
                    self.confidences.push_back(point);
                    if self.confidences.len() > 4096 {
                        self.confidences.pop_front();
                    }
                }
            }
        }
    }

    pub fn show_confidences(&self, ui: &mut egui::Ui, derived_neutral: bool) {
        let window = self.window.clamp(0.1, 30.);
        let origin = self.start.unwrap_or(0);
        let latest = self
            .confidences
            .back()
            .map_or(0., |p| relative_time(p.milliseconds, origin));
        let right = latest.max(window);
        let id = ("auto_confidences", self.generation);
        let window_id = ui.id().with(id).with("window");
        let previous_window = ui.data(|data| data.get_temp::<f64>(window_id));
        ui.data_mut(|data| data.insert_temp(window_id, window));
        Plot::new(id)
            .height(220.)
            .legend(egui_plot::Legend::default())
            .x_axis_label("Seconds")
            .y_axis_label("Confidence (%)")
            .allow_drag(egui::Vec2b::new(!self.autoscroll, false))
            .allow_zoom(false)
            .auto_bounds(egui::Vec2b::FALSE)
            .show(ui, |plot| {
                if self.autoscroll || previous_window.is_none() {
                    plot.set_plot_bounds_x((right - window)..=right);
                } else if previous_window != Some(window) {
                    let center = plot.plot_bounds().center().x;
                    plot.set_plot_bounds_x((center - window / 2.)..=(center + window / 2.));
                }
                plot.set_plot_bounds_y(0.0..=100.0);
                for (index, (name, color)) in [
                    ("Extension", egui::Color32::LIGHT_BLUE),
                    (
                        if derived_neutral {
                            "Neutral (derived)"
                        } else {
                            "Neutral"
                        },
                        egui::Color32::GRAY,
                    ),
                    ("Flexion", egui::Color32::LIGHT_GREEN),
                ]
                .into_iter()
                .enumerate()
                {
                    let mut segment = Vec::new();
                    let mut previous = None;
                    let mut number = 0;
                    for point in &self.confidences {
                        let time = relative_time(point.milliseconds, origin);
                        if previous.is_some_and(|last| time - last > 0.25) && !segment.is_empty() {
                            draw_segment(
                                plot,
                                name,
                                ("confidence", index, number),
                                std::mem::take(&mut segment),
                                color,
                            );
                            number += 1;
                        }
                        segment.push([time, f64::from(point.probability[index]) * 100.]);
                        previous = Some(time);
                    }
                    if !segment.is_empty() {
                        draw_segment(plot, name, ("confidence", index, number), segment, color);
                    }
                }
            });
    }

    pub fn show(&self, ui: &mut egui::Ui, mask: u8, double: bool, learned: bool) {
        let window = self.window.clamp(0.1, 30.);
        let right = self.latest.max(window);
        let boards = if double { 2 } else { 1 };
        if double && mask & 31 != 0 {
            ui.horizontal(|ui| {
                ui.colored_label(COLORS[0], "EMG 0");
                ui.colored_label(COLORS[1], "EMG 1");
            });
        }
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
                Plot::new(("mobile_spectrum", self.generation))
                    .height(195.)
                    .x_axis_label("Hz")
                    .y_axis_label(unit)
                    .include_x(0.)
                    .include_x(500.)
                    .auto_bounds(egui::Vec2b::new(true, self.autofit))
                    .show(ui, |plot| {
                        for (board, spectrum) in self.spectrum[..boards].iter().enumerate() {
                            draw_spectrum(plot, board, spectrum);
                        }
                    });
                continue;
            }
            let unit = if kind == 4 && learned {
                "Normalized command"
            } else {
                unit
            };
            let count = if kind == 5 || (kind == 4 && learned) {
                1
            } else {
                boards
            };
            if kind == 4 {
                for (board, history) in self.time[kind][..count].iter().enumerate() {
                    if let Some(p) = history.back() {
                        let input = if double && !learned {
                            format!("EMG {board} · ")
                        } else {
                            String::new()
                        };
                        ui.colored_label(
                            COLORS[board],
                            format!(
                                "{input}{} · {} {:.6} · mapped {:+.1} rad/s",
                                if learned {
                                    if p.value > 0. {
                                        "Flexion"
                                    } else if p.value < 0. {
                                        "Extension"
                                    } else {
                                        "Neutral"
                                    }
                                } else if p.detected {
                                    "Detected"
                                } else {
                                    "Below threshold"
                                },
                                if learned { "command" } else { "peak" },
                                p.value,
                                p.velocity
                            ),
                        );
                    }
                }
            }
            self.time_plot(ui, kind, unit, [right, window], false, count);
            if kind == 4 {
                self.time_plot(
                    ui,
                    kind,
                    "Mapped velocity (rad/s)",
                    [right, window],
                    true,
                    count,
                );
                if double && !learned {
                    if let Some(p) = self.time[COMBINED][0].back() {
                        ui.label(format!("Combined velocity {:+.2} rad/s", p.value));
                    }
                    self.time_plot(
                        ui,
                        COMBINED,
                        "Combined velocity (rad/s)",
                        [right, window],
                        false,
                        1,
                    );
                }
            }
        }
    }

    fn time_plot(
        &self,
        ui: &mut egui::Ui,
        kind: usize,
        unit: &str,
        [right, window]: [f64; 2],
        velocity: bool,
        boards: usize,
    ) {
        let origin = self.start.unwrap_or(0);
        let histories = &self.time[kind][..boards];
        let plot_id = ("mobile_time", self.generation, kind, velocity);
        let window_id = ui.id().with(plot_id).with("window");
        let previous_window = ui.data(|data| data.get_temp::<f64>(window_id));
        if histories.iter().any(|history| !history.is_empty()) {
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
                for (board, history) in histories.iter().enumerate() {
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
                    let color = if kind == COMBINED || (boards == 1 && velocity) {
                        egui::Color32::GOLD
                    } else {
                        COLORS[board]
                    };
                    for (index, data) in segments.into_iter().enumerate() {
                        if !data.is_empty() {
                            let label = if boards == 2 {
                                format!("EMG {board}")
                            } else {
                                unit.to_owned()
                            };
                            draw_segment(plot, &label, (kind, velocity, board, index), data, color);
                        }
                    }
                }
                if (self.autofit || previous_window.is_none()) && min.is_finite() {
                    let pad = ((max - min) * 0.05).max(0.000001);
                    plot.set_plot_bounds_y((min - pad)..=(max + pad));
                }
            });
    }
}

fn draw_spectrum(plot: &mut egui_plot::PlotUi<'_>, board: usize, spectrum: &[Option<f32>]) {
    let mut segment = Vec::new();
    for (bin, value) in spectrum.iter().enumerate() {
        if let Some(value) = value {
            segment.push([bin as f64 * 1000. / 256., f64::from(*value)]);
        } else if !segment.is_empty() {
            draw_segment(
                plot,
                &format!("EMG {board}"),
                (board, bin),
                std::mem::take(&mut segment),
                COLORS[board],
            );
        }
    }
    if !segment.is_empty() {
        draw_segment(
            plot,
            &format!("EMG {board}"),
            (board, FFT_BINS),
            segment,
            COLORS[board],
        );
    }
}

fn draw_segment(
    plot: &mut egui_plot::PlotUi<'_>,
    label: &str,
    id: impl std::hash::Hash,
    segment: Vec<[f64; 2]>,
    color: egui::Color32,
) {
    let id = egui::Id::new(id);
    if segment.len() == 1 {
        plot.points(
            egui_plot::Points::new(label, PlotPoints::from(segment))
                .color(color)
                .id(id),
        );
    } else {
        plot.line(
            Line::new(label, PlotPoints::from(segment))
                .color(color)
                .id(id),
        );
    }
}

fn relative_time(milliseconds: u32, origin: u32) -> f64 {
    f64::from(milliseconds.wrapping_sub(origin) as i32) / 1000.
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn confidence_batches_reassemble_all_three_classes_and_reject_invalid_values() {
        let mut payload = vec![2];
        payload.extend(1000u32.to_le_bytes());
        for (offset, values) in [(0u16, [0.2f32, 0.5, 0.3]), (40, [0.4, 0.4, 0.2])] {
            payload.extend(offset.to_le_bytes());
            for value in values {
                payload.extend(value.to_le_bytes());
            }
        }
        let header = [1, 7, 3, 0, 9, 0, 0, 0, 33, 0];
        let mut receiver = Assembly::default();
        assert!(
            receiver
                .push(&[header.as_slice(), &payload[..10]].concat())
                .is_none()
        );
        let mut last = header;
        last[6] = 10;
        let batch = receiver
            .push(&[last.as_slice(), &payload[10..]].concat())
            .unwrap();
        assert_eq!(batch.kind, 7);
        assert_eq!(batch.subscription_bit(), CONFIDENCE_MASK);
        let Samples::Confidences(points) = &batch.samples else {
            panic!("Expected confidences");
        };
        assert_eq!(points.len(), 2);
        assert_eq!(points[0].probability, [0.2, 0.5, 0.3]);
        assert_eq!(points[1].milliseconds, 1040);
        let mut graphs = Graphs::default();
        graphs.push(batch);
        assert_eq!(graphs.confidences.len(), 2);
        graphs.clear();
        assert!(graphs.confidences.is_empty());
        let mut independent = payload.clone();
        for (offset, value) in [(7, 0.8f32), (11, 0.9), (15, 0.7)] {
            independent[offset..offset + 4].copy_from_slice(&value.to_le_bytes());
        }
        assert!(decode(7, 3, &independent).is_some());
        assert!(decode(7, 3, &payload[..payload.len() - 1]).is_none());
        for invalid in [f32::NAN, f32::INFINITY, -0.1, 1.1] {
            let mut bad = payload.clone();
            bad[7..11].copy_from_slice(&invalid.to_le_bytes());
            assert!(decode(7, 3, &bad).is_none());
        }
    }

    #[test]
    fn recording_download_packets_do_not_enter_live_preview_decoder() {
        let mut receiver = Assembly::default();
        assert!(
            receiver
                .push(&[2, 16, 42, 0, 0, 0, 0, 0, 0, 0, 123])
                .is_none()
        );
    }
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

    #[test]
    fn double_batches_keep_separate_histories_and_route_combined_detection() {
        let payload = [1, 0, 0, 0, 0, 0, 0, 0, 0, 0x80, 0x3f];
        let mut receiver = Assembly::default();
        let mut graphs = Graphs::default();
        for (id, stream) in [0, 8, 6].into_iter().enumerate() {
            let header = [1, stream, 3, 0, id as u8, 0, 0, 0, 11, 0];
            let batch = receiver
                .push(&[header.as_slice(), &payload].concat())
                .unwrap();
            if stream == 6 {
                assert_eq!(batch.subscription_bit(), 16);
            }
            graphs.push(batch);
        }
        assert_eq!(graphs.time[0][0].len(), 1);
        assert_eq!(graphs.time[0][1].len(), 1);
        assert_eq!(graphs.time[COMBINED][0].len(), 1);
    }
}

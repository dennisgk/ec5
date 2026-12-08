use crate::ble::Work;
use crate::profile::{self, GAINS, Notch, Profile, Summary};
use crate::protocol::Mode;
use crate::{App, signals};
use eframe::egui;

impl App {
    pub fn config_ui(&mut self, ui: &mut egui::Ui) {
        ui.heading("Profiles");
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(
                    !self.busy && self.profiles.len() < profile::MAX_PROFILES as usize,
                    egui::Button::new("New profile"),
                )
                .clicked()
            {
                self.draft = Profile::default();
                self.draft_slot = 0;
                self.draft_revision = 0;
            }
            let source = self
                .profiles
                .iter()
                .find(|profile| profile.slot == self.draft_slot);
            if ui
                .add_enabled(
                    !self.busy
                        && source.is_some()
                        && self.profiles.len() < profile::MAX_PROFILES as usize,
                    egui::Button::new("Duplicate Profile"),
                )
                .on_hover_text("Save a copy of the selected profile's saved settings")
                .clicked()
                && let Some(source) = source
            {
                self.send(Work::DuplicateProfile {
                    slot: source.slot,
                    revision: source.revision,
                    name: profile::duplicate_name(&source.name, &self.profiles),
                });
            }
            if ui
                .add_enabled(!self.busy, egui::Button::new("Refresh profiles"))
                .clicked()
            {
                self.send(Work::ListProfiles);
            }
        });
        let mut selected = self.draft_slot;
        ui.add_enabled_ui(!self.busy && !self.profiles.is_empty(), |ui| {
            choose_profile(ui, "edit_profile", &self.profiles, &mut selected);
        });
        if selected != self.draft_slot
            && let Some(p) = self.profiles.iter().find(|p| p.slot == selected)
        {
            self.send(Work::ReadProfile(p.slot, p.revision));
        }
        ui.separator();
        ui.add_enabled_ui(!self.busy, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label("Profile type");
                let mut choice = if self.draft.detector != 0 {
                    self.draft.detector + 1
                } else {
                    u8::from(self.draft.double)
                };
                let names = [
                    "Single EMG Fourier",
                    "Double EMG Fourier",
                    "Double EMG Learned LDA",
                    "Double EMG Learned Neural",
                    "Double EMG Learned Trees",
                    "Double EMG Neural Hold (experimental)",
                    "Double EMG Neural 0001",
                    "Double EMG Trees Other",
                    "Double EMG Neural Other",
                    "Double EMG Dual Neural",
                    "Double EMG Dual Neural Neutral Priority",
                    "Double EMG On-Arm Dual Neural",
                    "Double EMG On-Arm Neutral Priority",
                    "Double EMG Weighted Dual Blend",
                ];
                egui::ComboBox::from_id_salt("movement")
                    .selected_text(names[choice as usize])
                    .show_ui(ui, |ui| {
                        for (index, name) in names.iter().enumerate() {
                            ui.selectable_value(&mut choice, index as u8, *name);
                        }
                    });
                self.draft.double = choice != 0;
                self.draft.set_detector(choice.saturating_sub(1));
            });
            if self.draft.detector != 0 {
                if self.draft.detector == 4 {
                    ui.label("Experimental · trained with raised-arm neutral examples. Held-out movement detection remains limited.");
                }
                ui.label(if self.draft.detector >= 6 {
                    "Both EMGs · amplifier 4× · PGA 4× · hardware 20–450 Hz"
                } else if self.draft.detector == 5 {
                    "Both EMGs · amplifier 16× · PGA 1× · hardware 70.9–152 Hz"
                } else {
                    "Both EMGs · amplifier 16× · PGA 1× · hardware 20–450 Hz"
                });
                ui.label(
                    "Fixed causal filters and learned flexion / neutral / extension detection.",
                );
                if self.draft.detector >= 6 {
                    if self.draft.detector == profile::BLEND_DETECTOR {
                        for (label, id, selected, weight) in [
                            (
                                "A", "blend_a",
                                &mut self.draft.blend_a, &mut self.draft.blend_weight_a,
                            ),
                            (
                                "B", "blend_b",
                                &mut self.draft.blend_b, &mut self.draft.blend_weight_b,
                            ),
                        ] {
                            ui.horizontal_wrapped(|ui| {
                                ui.label(label);
                                let selected_name = profile::DUAL_TYPES.iter()
                                    .find(|(kind, _)| kind == selected)
                                    .map_or("Select type", |(_, name)| *name);
                                egui::ComboBox::from_id_salt(id)
                                    .selected_text(selected_name)
                                    .show_ui(ui, |ui| {
                                        for (kind, name) in profile::DUAL_TYPES {
                                            ui.selectable_value(selected, kind, name);
                                        }
                                    });
                                ui.label("Weight");
                                let mut percent = *weight as f32 / 10.;
                                if ui.add(egui::DragValue::new(&mut percent)
                                    .range(0.0..=100.).speed(0.5).suffix("%"))
                                    .changed()
                                {
                                    *weight = (percent * 10.).round() as u16;
                                }
                            });
                        }
                        let total = self.draft.blend_weight_a + self.draft.blend_weight_b;
                        if total != 0 {
                            ui.label(format!(
                                "Effective blend: A {:.1}% / B {:.1}%",
                                100. * self.draft.blend_weight_a as f32 / total as f32,
                                100. * self.draft.blend_weight_b as f32 / total as f32,
                            ));
                        }
                        ui.label("Each type keeps its own onset gate. Signed outputs are blended before applying velocity limits.");
                    }
                    if (8..=11).contains(&self.draft.detector) {
                        ui.label(if matches!(self.draft.detector, 9 | 11) {
                            "Two independent networks · onset: 3 frames · minimum command: 5%"
                        } else {
                            "Two independent networks · derived neutral · graded difference output"
                        });
                    }
                    ui.checkbox(&mut self.draft.angle_confidence, "Use encoder angle for confidence thresholds");
                    let controls: Vec<(&str, &mut u16)> = if self.draft.angle_confidence {
                        vec![
                            ("Flexion threshold at 0°", &mut self.draft.flexion_confidence_zero),
                            ("Flexion threshold at maximum angle", &mut self.draft.flexion_confidence_maximum),
                            ("Extension threshold at 0°", &mut self.draft.extension_confidence_zero),
                            ("Extension threshold at maximum angle", &mut self.draft.extension_confidence_maximum),
                        ]
                    } else {
                        vec![
                            ("Flexion confidence threshold", &mut self.draft.flexion_confidence),
                            ("Extension confidence threshold", &mut self.draft.extension_confidence),
                        ]
                    };
                    for (label, value) in controls {
                        ui.horizontal_wrapped(|ui| {
                            ui.label(label);
                            let mut percent = *value as f32 / 10.;
                            if ui.add(egui::DragValue::new(&mut percent).range(0.0..=99.9).speed(0.1).suffix("%"))
                                .changed()
                            {
                                *value = (percent * 10.).round() as u16;
                            }
                        });
                    }
                    if self.draft.angle_confidence {
                        ui.label("Thresholds interpolate linearly from calibrated 0° to Maximum angle. Calibration and fresh encoder feedback are required.");
                    }
                    ui.label("Speed follows an S-curve from zero at each direction's threshold to full speed at 100%. Neutral stops.");
                }
                signed_tenth(
                    ui,
                    "Flexion maximum velocity",
                    &mut self.draft.flexion_maximum,
                    0.0..=50.0,
                    " rad/s",
                );
                signed_tenth(
                    ui,
                    "Extension minimum velocity",
                    &mut self.draft.extension_minimum,
                    -50.0..=0.0,
                    " rad/s",
                );
                ui.horizontal_wrapped(|ui| {
                    ui.label("Maximum angle");
                    ui.add(
                        egui::DragValue::new(&mut self.draft.maximum_angle)
                            .range(0.1..=180.0)
                            .suffix("°")
                            .speed(0.1),
                    );
                });
                ui.horizontal_wrapped(|ui| {
                    ui.checkbox(&mut self.draft.resend_enabled, "Resend hardware parameters");
                    ui.add(
                        egui::DragValue::new(&mut self.draft.resend_ms)
                            .range(100..=65535)
                            .suffix(" ms")
                            .speed(100),
                    );
                });
            } else {
                let mut board = if self.draft.double {
                    self.edit_board
                } else {
                    self.draft.board
                };
                ui.horizontal_wrapped(|ui| {
                    ui.label("EMG input");
                    ui.radio_value(&mut board, 0, "EMG 0");
                    ui.radio_value(&mut board, 1, "EMG 1");
                    if self.draft.double {
                        ui.small("Both EMGs are used. Select one to edit its settings.");
                    }
                });
                if self.draft.double {
                    self.edit_board = board;
                } else if self.draft.board != board {
                    self.draft.inputs[board as usize] =
                        self.draft.inputs[self.draft.board as usize].clone();
                    self.draft.board = board;
                }
                let input = &mut self.draft.inputs[board as usize];
                ui.push_id(("emg_input", board), |ui| {
                    gain(ui, "Amplifier gain", &mut input.amplifier);
                    gain(ui, "ADC PGA gain", &mut input.pga);
                    tenth_hz(ui, "High-pass", &mut input.high_pass, 3.3..=70.9);
                    tenth_hz(ui, "Low-pass", &mut input.low_pass, 152.0..=450.0);
                    if self.draft_slot != 0
                        && self.runtime.board == board
                        && self.runtime.slot == self.draft_slot
                        && self.runtime.revision == self.draft_revision
                    {
                        ui.label(format!(
                            "Applied cutoffs {:.1} Hz / {:.1} Hz",
                            self.runtime.applied_high_pass, self.runtime.applied_low_pass
                        ));
                    }
                    ui.separator();
                    ui.heading("Software filters");
                    let mut remove = None;
                    for (index, filter) in input.notches.iter_mut().enumerate() {
                        ui.push_id(("notch", index), |ui| {
                            ui.group(|ui| {
                                ui.horizontal_wrapped(|ui| {
                                    ui.label("Notch filter");
                                    if ui.button("Remove").clicked() {
                                        remove = Some(index);
                                    }
                                });
                                tenth_hz(ui, "Frequency", &mut filter.frequency, 1.0..=499.0);
                                tenth_hz(ui, "Width", &mut filter.width, 0.1..=100.0);
                                signed_tenth(ui, "Center", &mut filter.center, -60.0..=-0.1, " dB");
                            });
                        });
                    }
                    if let Some(index) = remove {
                        input.notches.remove(index);
                    }
                    if ui
                        .add_enabled(input.notches.len() < 8, egui::Button::new("Add Filter"))
                        .clicked()
                    {
                        input.notches.push(Notch::default());
                    }
                    ui.separator();
                    ui.horizontal_wrapped(|ui| {
                        ui.label("Detection Type");
                        egui::ComboBox::from_id_salt("detection_type")
                            .selected_text("Fourier")
                            .show_ui(ui, |ui| {
                                ui.selectable_label(true, "Fourier").clicked();
                            });
                    });
                    ui.heading("Fourier Detection");
                    ui.label("Ignored Fourier Segments");
                    let mut remove = None;
                    for (index, [from, to]) in input.ignored.iter_mut().enumerate() {
                        ui.push_id(("ignored", index), |ui| {
                            ui.horizontal_wrapped(|ui| {
                                ui.add(
                                    egui::DragValue::new(from)
                                        .prefix("From ")
                                        .suffix(" Hz")
                                        .range(0.0..=500.0)
                                        .speed(0.1),
                                );
                                ui.add(
                                    egui::DragValue::new(to)
                                        .prefix("To ")
                                        .suffix(" Hz")
                                        .range(0.0..=500.0)
                                        .speed(0.1),
                                );
                                if ui.button("Remove").clicked() {
                                    remove = Some(index);
                                }
                            });
                        });
                    }
                    if let Some(index) = remove {
                        input.ignored.remove(index);
                    }
                    if ui
                        .add_enabled(input.ignored.len() < 16, egui::Button::new("Add Segment"))
                        .clicked()
                    {
                        input.ignored.push([50., 70.]);
                    }
                    ui.separator();
                    ui.heading("Control Motor by EMG");
                    peak(ui, "Minimum FFT peak", &mut input.minimum_peak);
                    signed_tenth(
                        ui,
                        "Minimum velocity",
                        &mut input.minimum_velocity,
                        -50.0..=50.0,
                        " rad/s",
                    );
                    peak(ui, "Maximum FFT peak", &mut input.maximum_peak);
                    signed_tenth(
                        ui,
                        "Maximum velocity",
                        &mut input.maximum_velocity,
                        -50.0..=50.0,
                        " rad/s",
                    );
                });
                egui::CollapsingHeader::new("Advanced Settings").show(ui, |ui| {
                    ui.horizontal_wrapped(|ui| {
                        ui.checkbox(&mut self.draft.resend_enabled, "Resend hardware parameters");
                        ui.label("Every");
                        ui.add(
                            egui::DragValue::new(&mut self.draft.resend_ms)
                                .range(100..=65535)
                                .speed(100)
                                .suffix(" ms"),
                        );
                    });
                    ui.horizontal_wrapped(|ui| {
                        ui.label("Integration window");
                        ui.add(
                            egui::DragValue::new(&mut self.draft.integration_ms)
                                .range(10..=1000)
                                .suffix(" ms"),
                        );
                    });
                    ui.horizontal_wrapped(|ui| {
                        ui.label("FFT hop");
                        egui::ComboBox::from_id_salt("fft_hop")
                            .selected_text(format!("{} samples", self.draft.hop))
                            .show_ui(ui, |ui| {
                                for hop in [64, 128, 256] {
                                    ui.selectable_value(
                                        &mut self.draft.hop,
                                        hop,
                                        format!("{hop} samples"),
                                    );
                                }
                            });
                    });
                    ui.horizontal_wrapped(|ui| {
                        ui.label("FFT window");
                        egui::ComboBox::from_id_salt("fft_window")
                            .selected_text(if self.draft.window == 1 {
                                "Hann"
                            } else {
                                "Rectangular"
                            })
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut self.draft.window, 1, "Hann");
                                ui.selectable_value(&mut self.draft.window, 0, "Rectangular");
                            });
                    });
                    ui.checkbox(&mut self.draft.remove_mean, "Remove mean")
                        .on_hover_text(
                            "Subtract the mean from each FFT window before computing the spectrum.",
                        );
                    ui.horizontal_wrapped(|ui| {
                        ui.label("Maximum angle");
                        ui.add(
                            egui::DragValue::new(&mut self.draft.maximum_angle)
                                .range(0.1..=180.0)
                                .suffix("°")
                                .speed(0.1),
                        );
                    });
                });
                if self.draft.double {
                    signed_tenth(
                        ui,
                        "Absolute Velocity Minimum",
                        &mut self.draft.absolute_velocity_minimum,
                        0.0..=50.0,
                        " rad/s",
                    );
                }
            }
            ui.separator();
            ui.label("Profile name");
            ui.add(egui::TextEdit::singleline(&mut self.draft.name).char_limit(32));
            if ui.button("Save").clicked() {
                match self.draft.encode() {
                    Ok(_) => self.send(Work::SaveProfile {
                        slot: self.draft_slot,
                        revision: self.draft_revision,
                        profile: self.draft.clone(),
                    }),
                    Err(error) => self.error = error,
                }
            }
        });
    }

    fn active_name(&mut self) -> String {
        let key = (self.runtime.slot, self.runtime.revision);
        if let Some(profile) = self.profiles.iter().find(|p| (p.slot, p.revision) == key) {
            return profile.name.clone();
        }
        if let Some(profile) = &self.active_profile {
            return profile.name.clone();
        }
        if !self.busy && self.active_lookup != Some(key) {
            self.active_lookup = Some(key);
            self.send(Work::ReadProfile(profile::ACTIVE_PROFILE_SLOT, key.1));
        }
        format!("Profile {} · revision {}", key.0, key.1)
    }

    pub fn auto_ui(&mut self, ui: &mut egui::Ui) {
        let active = self.runtime.mode == Mode::Auto;
        ui.heading("Auto");
        let mut pineapple = self.runtime.pineapple_mode;
        if ui
            .add_enabled(
                !self.busy && self.state.bluetooth,
                egui::Checkbox::new(&mut pineapple, "Pineapple Mode"),
            )
            .on_hover_text("Dual-network profiles: accept externally moved positions while detection is neutral. Can be changed while Auto is running.")
            .changed()
        {
            self.send(Work::Command(20, vec![u8::from(pineapple)]));
        }
        if active {
            ui.label(self.active_name());
        } else {
            ui.add_enabled_ui(!self.busy && self.runtime.mode == Mode::Stopped, |ui| {
                choose_profile(ui, "auto_profile", &self.profiles, &mut self.auto_slot);
            });
        }
        ui.horizontal_wrapped(|ui| {
            if ui.button("Stop").clicked() {
                self.send(Work::Command(7, Vec::new()));
            }
            let stopped = self.runtime.mode == Mode::Stopped;
            if ui
                .add_enabled(
                    stopped && !self.busy,
                    egui::Button::new("Calibrate zero degrees"),
                )
                .clicked()
            {
                self.send(Work::Command(1, Vec::new()));
            }
            let profile = self.profiles.iter().find(|p| p.slot == self.auto_slot);
            if ui
                .add_enabled(
                    stopped
                        && !self.busy
                        && self.state.calibrated
                        && !self.state.fault
                        && self.state.bluetooth
                        && profile.is_some(),
                    egui::Button::new("Enable auto"),
                )
                .clicked()
                && let Some(profile) = profile
            {
                self.send(Work::Command(
                    13,
                    profile::key(profile.slot, profile.revision),
                ));
            }
        });
        let status = if self.state.fault {
            "Motor fault"
        } else if self.runtime.mode == Mode::Angle {
            "Angle Control active"
        } else if self.runtime.recovering {
            "Returning to range"
        } else if active && self.runtime.waiting_for_fft {
            "Holding · waiting for fresh EMG detection"
        } else if active {
            "Auto active"
        } else if !self.state.calibrated {
            "Calibrate zero to enable Auto"
        } else {
            "Stopped"
        };
        ui.label(status);
        if ui
            .add_enabled(!self.busy, egui::Button::new("Refresh detector timing"))
            .clicked()
        {
            self.send(Work::Command(19, Vec::new()));
        }
        if !self.detector_timing.is_empty() {
            ui.label(&self.detector_timing);
        }
        ui.label(format!(
            "Encoder {:.1}° · target {:.1}°",
            self.state.measured, self.state.target
        ));
        let confidence_profile = if active {
            self.profiles
                .iter()
                .find(|p| p.slot == self.runtime.slot && p.revision == self.runtime.revision)
                .or(self.active_profile.as_ref())
        } else {
            self.profiles.iter().find(|p| p.slot == self.auto_slot)
        };
        let derived_neutral = confidence_profile.is_some_and(|p| p.detector >= 8);
        if confidence_profile.is_some_and(|p| (2..=profile::MAX_DETECTOR).contains(&p.detector)) {
            ui.heading("Confidences");
            let mut streaming = self.runtime.mask & signals::CONFIDENCE_MASK != 0;
            if ui
                .add_enabled(
                    active && !self.busy,
                    egui::Checkbox::new(&mut streaming, "Stream confidences"),
                )
                .changed()
            {
                let mut data = profile::key(self.runtime.slot, self.runtime.revision);
                data.push(if streaming {
                    self.runtime.mask | signals::CONFIDENCE_MASK
                } else {
                    self.runtime.mask & !signals::CONFIDENCE_MASK
                });
                self.send(Work::Command(14, data));
            }
            ui.horizontal_wrapped(|ui| {
                ui.checkbox(&mut self.graphs.autoscroll, "Autoscroll X");
                ui.label("X window");
                if ui
                    .add(
                        egui::DragValue::new(&mut self.graphs.window)
                            .range(0.1..=30.)
                            .speed(0.1)
                            .suffix(" s"),
                    )
                    .changed()
                {
                    self.window_text = self.graphs.window.to_string();
                }
            });
            if derived_neutral {
                ui.label("Independent movement scores; neutral is derived from the gated command. Values need not sum to 100%.");
            }
            self.graphs.show_confidences(ui, derived_neutral);
        }
        if let Some(model) = &self.model {
            let size = ui.available_width().clamp(100., 1024.);
            model.draw(self.state.measured);
            ui.image((model.texture, egui::vec2(size, size)));
        }
    }

    pub fn signals_ui(&mut self, ui: &mut egui::Ui) {
        ui.heading("Signals");
        if self.runtime.mode == Mode::Angle {
            ui.label("Stop Angle Control to use Signals.");
            return;
        }
        let streaming = self.runtime.mask & 63 != 0;
        let auto = self.runtime.mode == Mode::Auto;
        if auto {
            let name = self.active_name();
            ui.add_enabled_ui(false, |ui| {
                egui::ComboBox::from_id_salt("signals_profile")
                    .selected_text(name)
                    .show_ui(ui, |_| {});
            });
        } else {
            let previous = self.signal_slot;
            ui.add_enabled_ui(!self.busy, |ui| {
                choose_profile(ui, "signals_profile", &self.profiles, &mut self.signal_slot);
            });
            if streaming && previous != self.signal_slot {
                self.subscribe(self.signal_mask);
            }
            ui.label("Preview · motor output inhibited");
        }
        if self.runtime.board == 2 {
            ui.label("EMG 0 and EMG 1");
        } else if self.runtime.slot != 0 {
            ui.label(format!(
                "EMG {} · applied cutoffs {:.1} Hz / {:.1} Hz",
                self.runtime.board, self.runtime.applied_high_pass, self.runtime.applied_low_pass
            ));
        }
        if ui
            .add_enabled(
                !self.busy
                    && (streaming || (self.signal_mask != 0 && (auto || self.signal_slot != 0))),
                egui::Button::new(if streaming {
                    "Disable Streaming"
                } else {
                    "Enable Streaming"
                }),
            )
            .clicked()
        {
            self.subscribe(if streaming { 0 } else { self.signal_mask });
        }
        ui.horizontal_wrapped(|ui| {
            ui.checkbox(&mut self.graphs.autoscroll, "Autoscroll X");
            ui.checkbox(&mut self.graphs.autofit, "Autofit Y");
            ui.label("X window (s)");
            let changed = ui
                .add(egui::TextEdit::singleline(&mut self.window_text).desired_width(65.))
                .changed();
            if changed
                && let Ok(seconds) = self.window_text.parse::<f64>()
                && (0.1..=30.0).contains(&seconds)
            {
                self.graphs.window = seconds;
            }
        });
        let mut mask = self.signal_mask;
        ui.add_enabled_ui(!self.busy, |ui| {
            ui.horizontal_wrapped(|ui| {
                for (index, label) in signals::LABELS.into_iter().enumerate() {
                    let bit = 1 << index;
                    let mut checked = mask & bit != 0;
                    if ui.checkbox(&mut checked, label).changed() {
                        mask = if checked { mask | bit } else { mask & !bit };
                    }
                }
            });
        });
        if mask != self.signal_mask {
            self.signal_mask = mask;
            if streaming {
                self.subscribe(mask);
            }
        }
        let learned = self
            .active_profile
            .as_ref()
            .is_some_and(|p| p.detector != 0)
            || self.profiles.iter().any(|p| {
                p.slot == self.runtime.slot
                    && p.revision == self.runtime.revision
                    && p.detector != 0
            });
        self.graphs
            .show(ui, self.signal_mask, self.runtime.board == 2, learned);
    }

    fn subscribe(&mut self, mask: u8) {
        let mask = mask
            | if self.runtime.mode == Mode::Auto {
                self.runtime.mask & signals::CONFIDENCE_MASK
            } else {
                0
            };
        let mut data = if mask == 0 {
            profile::key(0, 0)
        } else if self.runtime.mode == Mode::Auto {
            profile::key(self.runtime.slot, self.runtime.revision)
        } else if let Some(p) = self.profiles.iter().find(|p| p.slot == self.signal_slot) {
            profile::key(p.slot, p.revision)
        } else {
            self.error = "Select a saved profile".into();
            return;
        };
        data.push(mask);
        self.send(Work::Command(14, data));
    }
}

fn choose_profile(ui: &mut egui::Ui, id: &str, profiles: &[Summary], selected: &mut u8) {
    let name = profiles
        .iter()
        .find(|p| p.slot == *selected)
        .map_or("Select profile", |p| p.name.as_str());
    egui::ComboBox::from_id_salt(id)
        .selected_text(name)
        .show_ui(ui, |ui| {
            for p in profiles {
                ui.selectable_value(selected, p.slot, &p.name);
            }
        });
}

fn gain(ui: &mut egui::Ui, label: &str, gain: &mut u8) {
    ui.horizontal_wrapped(|ui| {
        ui.label(label);
        egui::ComboBox::from_id_salt(label)
            .selected_text(format!("{gain}×"))
            .show_ui(ui, |ui| {
                for value in GAINS {
                    ui.selectable_value(gain, value, format!("{value}×"));
                }
            });
    });
}

fn tenth_hz(ui: &mut egui::Ui, label: &str, value: &mut u16, range: std::ops::RangeInclusive<f32>) {
    let mut n = *value as i16;
    signed_tenth(ui, label, &mut n, range, " Hz");
    *value = n as u16;
}

fn signed_tenth(
    ui: &mut egui::Ui,
    label: &str,
    value: &mut i16,
    range: std::ops::RangeInclusive<f32>,
    unit: &str,
) {
    let mut shown = f32::from(*value) / 10.;
    ui.horizontal_wrapped(|ui| {
        ui.label(label);
        if ui
            .add(
                egui::DragValue::new(&mut shown)
                    .range(range)
                    .speed(0.1)
                    .fixed_decimals(1)
                    .suffix(unit),
            )
            .changed()
        {
            *value = (shown * 10.).round() as i16;
        }
    });
}

fn peak(ui: &mut egui::Ui, label: &str, value: &mut f32) {
    ui.horizontal_wrapped(|ui| {
        ui.label(label);
        ui.add(
            egui::DragValue::new(value)
                .speed(0.0001)
                .max_decimals(8)
                .suffix(" mV²/Hz"),
        );
    });
}

pub const MAX_PROFILES: u8 = 128;
pub const ACTIVE_PROFILE_SLOT: u8 = 0xff;
const _: () = assert!(ACTIVE_PROFILE_SLOT > MAX_PROFILES);
pub const MAX_BYTES: usize = 448;
pub const MAX_DETECTOR: u8 = 12;
pub const BLEND_DETECTOR: u8 = 12;
pub const DUAL_TYPES: [(u8, &str); 4] = [
    (8, "Dual Neural"),
    (9, "Dual Neural Neutral Priority"),
    (10, "On-Arm Dual Neural"),
    (11, "On-Arm Neutral Priority"),
];
pub const GAINS: [u8; 8] = [1, 2, 4, 8, 16, 32, 64, 128];
const SINGLE_VERSION: u8 = 2;
const DOUBLE_VERSION: u8 = 3;
const DEFAULT_RESEND_MS: u16 = 1000;

#[derive(Clone, Debug, PartialEq)]
pub struct Summary {
    pub slot: u8,
    pub revision: u32,
    pub name: String,
    pub double: bool,
    pub detector: u8,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Notch {
    pub frequency: u16,
    pub width: u16,
    pub center: i16,
}

impl Default for Notch {
    fn default() -> Self {
        Self {
            frequency: 600,
            width: 20,
            center: -30,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Input {
    pub amplifier: u8,
    pub pga: u8,
    pub high_pass: u16,
    pub low_pass: u16,
    pub notches: Vec<Notch>,
    pub ignored: Vec<[f32; 2]>,
    pub minimum_peak: f32,
    pub maximum_peak: f32,
    pub minimum_velocity: i16,
    pub maximum_velocity: i16,
}

impl Default for Input {
    fn default() -> Self {
        Self {
            amplifier: 16,
            pga: 1,
            high_pass: 200,
            low_pass: 4500,
            notches: Vec::new(),
            ignored: Vec::new(),
            minimum_peak: 0.001,
            maximum_peak: 0.01,
            minimum_velocity: 0,
            maximum_velocity: 0,
        }
    }
}

impl Input {
    fn validate(&self) -> Result<(), String> {
        if !GAINS.contains(&self.amplifier)
            || !GAINS.contains(&self.pga)
            || !(33..=709).contains(&self.high_pass)
            || !(1520..=4500).contains(&self.low_pass)
        {
            return Err("Check gains and hardware cutoffs".into());
        }
        if self.notches.len() > 8
            || self.notches.iter().any(|n| {
                !(10..=4990).contains(&n.frequency)
                    || !(1..=1000).contains(&n.width)
                    || n.width >= 2 * n.frequency
                    || n.width >= 2 * (5000 - n.frequency)
                    || !(-600..=-1).contains(&n.center)
            })
        {
            return Err("Notch width must stay within 0–500 Hz and center must be negative".into());
        }
        if self.ignored.len() > 16
            || self.ignored.iter().any(|[low, high]| {
                !(0.0..=500.0).contains(low) || !(0.0..=500.0).contains(high) || low >= high
            })
        {
            return Err("Ignored segments need a lower and higher frequency in 0–500 Hz".into());
        }
        if !self.minimum_peak.is_finite()
            || !self.maximum_peak.is_finite()
            || self.minimum_peak <= 0.
            || self.maximum_peak <= self.minimum_peak
            || !(-500..=500).contains(&self.minimum_velocity)
            || !(-500..=500).contains(&self.maximum_velocity)
            || i32::from(self.minimum_velocity) * i32::from(self.maximum_velocity) < 0
        {
            return Err(
                "Peaks must be positive and increasing. Nonzero velocities need the same sign"
                    .into(),
            );
        }
        Ok(())
    }

    fn encode(&self, out: &mut Vec<u8>) {
        out.extend([self.amplifier, self.pga]);
        out.extend(self.high_pass.to_le_bytes());
        out.extend(self.low_pass.to_le_bytes());
        out.push(self.notches.len() as u8);
        for notch in &self.notches {
            out.extend(notch.frequency.to_le_bytes());
            out.extend(notch.width.to_le_bytes());
            out.extend(notch.center.to_le_bytes());
        }
        out.push(self.ignored.len() as u8);
        for segment in &self.ignored {
            out.extend(crate::protocol::floats(segment));
        }
        out.extend(crate::protocol::floats(&[
            self.minimum_peak,
            self.maximum_peak,
        ]));
        out.extend(self.minimum_velocity.to_le_bytes());
        out.extend(self.maximum_velocity.to_le_bytes());
    }

    fn decode(data: &mut Decoder<'_>) -> Result<Self, String> {
        let amplifier = data.byte()?;
        let pga = data.byte()?;
        let high_pass = data.word()?;
        let low_pass = data.word()?;
        let notch_count = data.byte()?;
        if notch_count > 8 {
            return Err("Invalid notch count".into());
        }
        let mut notches = Vec::new();
        for _ in 0..notch_count {
            notches.push(Notch {
                frequency: data.word()?,
                width: data.word()?,
                center: data.word()? as i16,
            });
        }
        let range_count = data.byte()?;
        if range_count > 16 {
            return Err("Invalid ignored segment count".into());
        }
        let mut ignored = Vec::new();
        for _ in 0..range_count {
            ignored.push([data.float()?, data.float()?]);
        }
        Ok(Self {
            amplifier,
            pga,
            high_pass,
            low_pass,
            notches,
            ignored,
            minimum_peak: data.float()?,
            maximum_peak: data.float()?,
            minimum_velocity: data.word()? as i16,
            maximum_velocity: data.word()? as i16,
        })
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Profile {
    pub name: String,
    pub double: bool,
    pub detector: u8,
    pub flexion_maximum: i16,
    pub extension_minimum: i16,
    pub flexion_confidence: u16,
    pub extension_confidence: u16,
    pub angle_confidence: bool,
    pub flexion_confidence_zero: u16,
    pub flexion_confidence_maximum: u16,
    pub extension_confidence_zero: u16,
    pub extension_confidence_maximum: u16,
    pub blend_a: u8,
    pub blend_b: u8,
    pub blend_weight_a: u16,
    pub blend_weight_b: u16,
    pub board: u8,
    pub inputs: [Input; 2],
    pub absolute_velocity_minimum: i16,
    pub integration_ms: u16,
    pub hop: u16,
    pub window: u8,
    pub remove_mean: bool,
    pub maximum_angle: f32,
    pub resend_enabled: bool,
    pub resend_ms: u16,
}

impl Default for Profile {
    fn default() -> Self {
        Self {
            name: String::new(),
            double: false,
            detector: 0,
            flexion_maximum: 0,
            extension_minimum: 0,
            flexion_confidence: 500,
            extension_confidence: 500,
            angle_confidence: false,
            flexion_confidence_zero: 400,
            flexion_confidence_maximum: 700,
            extension_confidence_zero: 700,
            extension_confidence_maximum: 400,
            blend_a: 10,
            blend_b: 9,
            blend_weight_a: 500,
            blend_weight_b: 500,
            board: 0,
            inputs: Default::default(),
            absolute_velocity_minimum: 5,
            integration_ms: 100,
            hop: 128,
            window: 1,
            remove_mean: true,
            maximum_angle: 120.,
            resend_enabled: false,
            resend_ms: DEFAULT_RESEND_MS,
        }
    }
}

pub fn supports_version(version: u8) -> bool {
    (1..=19).contains(&version)
}

impl Profile {
    pub fn set_detector(&mut self, detector: u8) {
        if detector != self.detector && (8..=12).contains(&detector) {
            self.extension_confidence = 250;
            self.flexion_confidence = 400;
            self.angle_confidence = false;
        }
        self.detector = detector;
    }

    pub fn encode(&self) -> Result<Vec<u8>, String> {
        let name = self.name.trim();
        validate_name(name)?;
        if self.detector > 0 {
            if self.detector == BLEND_DETECTOR
                && (!(8..=11).contains(&self.blend_a)
                    || !(8..=11).contains(&self.blend_b)
                    || self.blend_a == self.blend_b
                    || self.blend_weight_a > 1000
                    || self.blend_weight_b > 1000
                    || self.blend_weight_a + self.blend_weight_b == 0)
            {
                return Err(
                    "Choose two different dual-network types and nonzero total blend weight".into(),
                );
            }
            if self.detector > MAX_DETECTOR
                || !self.double
                || !(0..=500).contains(&self.flexion_maximum)
                || !(-500..=0).contains(&self.extension_minimum)
                || !self.maximum_angle.is_finite()
                || self.maximum_angle <= 0.
                || self.maximum_angle > 180.
                || self.resend_ms < 100
                || self.flexion_confidence > 999
                || self.extension_confidence > 999
                || self.flexion_confidence_zero > 999
                || self.flexion_confidence_maximum > 999
                || self.extension_confidence_zero > 999
                || self.extension_confidence_maximum > 999
            {
                return Err(
                    "Check learned profile velocity limits, confidence thresholds, maximum angle, and resend interval"
                        .into(),
                );
            }
            let version = if self.detector >= 6 {
                7 + self.detector
            } else {
                3 + self.detector
            };
            let mut out = vec![version, name.len() as u8];
            out.extend(name.as_bytes());
            out.extend(self.flexion_maximum.to_le_bytes());
            out.extend(self.extension_minimum.to_le_bytes());
            out.extend(self.maximum_angle.to_le_bytes());
            out.push(u8::from(self.resend_enabled));
            out.extend(self.resend_ms.to_le_bytes());
            if self.detector >= 6 {
                out.extend(self.flexion_confidence.to_le_bytes());
                out.extend(self.extension_confidence.to_le_bytes());
                out.push(u8::from(self.angle_confidence));
                out.extend(self.flexion_confidence_zero.to_le_bytes());
                out.extend(self.flexion_confidence_maximum.to_le_bytes());
                out.extend(self.extension_confidence_zero.to_le_bytes());
                out.extend(self.extension_confidence_maximum.to_le_bytes());
            }
            if self.detector == BLEND_DETECTOR {
                out.extend([self.blend_a, self.blend_b]);
                out.extend(self.blend_weight_a.to_le_bytes());
                out.extend(self.blend_weight_b.to_le_bytes());
            }
            return Ok(out);
        }
        if self.board > 1 {
            return Err("Invalid EMG board".into());
        }
        for (board, input) in self.inputs.iter().enumerate() {
            if self.double || board == self.board as usize {
                input
                    .validate()
                    .map_err(|error| format!("EMG {board}: {error}"))?;
            }
        }
        if self.double {
            let [a, b] = &self.inputs;
            if a.maximum_velocity == 0
                || b.maximum_velocity == 0
                || i32::from(a.minimum_velocity) * i32::from(b.minimum_velocity) >= 0
            {
                return Err("Double EMG requires two positive velocities on one EMG and two negative velocities on the other".into());
            }
            if !(0..=500).contains(&self.absolute_velocity_minimum) {
                return Err("Absolute Velocity Minimum must be between 0 and 50 rad/s".into());
            }
        }
        if !(10..=1000).contains(&self.integration_ms)
            || ![64, 128, 256].contains(&self.hop)
            || self.window > 1
            || !self.maximum_angle.is_finite()
            || self.maximum_angle <= 0.
            || self.maximum_angle > 180.
        {
            return Err("Check the FFT, integration, and maximum angle settings".into());
        }
        if self.resend_ms < 100 {
            return Err("Hardware resend interval must be at least 100 ms".into());
        }
        let version = if self.double {
            DOUBLE_VERSION
        } else {
            SINGLE_VERSION
        };
        let mut out = vec![version, name.len() as u8];
        out.extend(name.as_bytes());
        if self.double {
            self.inputs[0].encode(&mut out);
            self.inputs[1].encode(&mut out);
        } else {
            out.push(self.board);
            self.inputs[self.board as usize].encode(&mut out);
        }
        out.extend(self.integration_ms.to_le_bytes());
        out.extend(self.hop.to_le_bytes());
        out.extend([self.window, u8::from(self.remove_mean)]);
        out.extend(self.maximum_angle.to_le_bytes());
        out.push(u8::from(self.resend_enabled));
        out.extend(self.resend_ms.to_le_bytes());
        if self.double {
            out.extend(self.absolute_velocity_minimum.to_le_bytes());
        }
        Ok(out)
    }

    pub fn decode(bytes: &[u8]) -> Result<Self, String> {
        let mut data = Decoder(bytes);
        let version = data.byte()?;
        if !supports_version(version) || bytes.len() > MAX_BYTES {
            return Err("Unsupported profile format".into());
        }
        let name_len = data.byte()? as usize;
        let name = std::str::from_utf8(data.take(name_len)?)
            .map_err(|_| "Invalid profile name")?
            .to_owned();
        let mut profile = Self {
            name,
            double: version >= DOUBLE_VERSION,
            ..Self::default()
        };
        if version >= 4 {
            profile.detector = if version >= 13 {
                version - 7
            } else if version >= 11 {
                version - 5
            } else {
                version - 3
            };
            profile.flexion_maximum = data.word()? as i16;
            profile.extension_minimum = data.word()? as i16;
            profile.maximum_angle = data.float()?;
            let enabled = data.byte()?;
            profile.resend_enabled = enabled != 0;
            profile.resend_ms = data.word()?;
            if version >= 11 {
                profile.flexion_confidence = data.word()?;
                profile.extension_confidence = data.word()?;
            }
            if version >= 13 {
                let enabled = data.byte()?;
                if enabled > 1 {
                    return Err("Invalid angle confidence flag".into());
                }
                profile.angle_confidence = enabled != 0;
                profile.flexion_confidence_zero = data.word()?;
                profile.flexion_confidence_maximum = data.word()?;
                profile.extension_confidence_zero = data.word()?;
                profile.extension_confidence_maximum = data.word()?;
            }
            if version == 19 {
                profile.blend_a = data.byte()?;
                profile.blend_b = data.byte()?;
                profile.blend_weight_a = data.word()?;
                profile.blend_weight_b = data.word()?;
            }
            if !data.0.is_empty() || enabled > 1 || profile.name.trim() != profile.name {
                return Err("Invalid learned profile fields".into());
            }
            profile.encode()?;
            return Ok(profile);
        }
        if profile.double {
            profile.inputs = [Input::decode(&mut data)?, Input::decode(&mut data)?];
        } else {
            profile.board = data.byte()?;
            let input = profile
                .inputs
                .get_mut(profile.board as usize)
                .ok_or("Invalid EMG board")?;
            *input = Input::decode(&mut data)?;
        }
        profile.integration_ms = data.word()?;
        profile.hop = data.word()?;
        profile.window = data.byte()?;
        let remove_mean = data.byte()?;
        profile.remove_mean = remove_mean != 0;
        profile.maximum_angle = data.float()?;
        let resend_enabled = if version >= SINGLE_VERSION {
            let enabled = data.byte()?;
            profile.resend_enabled = enabled != 0;
            profile.resend_ms = data.word()?;
            enabled
        } else {
            0
        };
        if profile.double {
            profile.absolute_velocity_minimum = data.word()? as i16;
        }
        if !data.0.is_empty()
            || remove_mean > 1
            || resend_enabled > 1
            || profile.name.trim() != profile.name
        {
            return Err("Invalid profile fields".into());
        }
        profile.encode()?;
        Ok(profile)
    }
}

pub fn validate_name(name: &str) -> Result<(), String> {
    if name.is_empty() || name.len() > 32 || name.chars().any(char::is_control) {
        return Err("Enter a profile name of 1–32 UTF-8 bytes".into());
    }
    Ok(())
}

pub fn duplicate_name(source: &str, profiles: &[Summary]) -> String {
    for number in 1..=profiles.len() + 1 {
        let suffix = if number == 1 {
            " Copy".to_owned()
        } else {
            format!(" Copy {number}")
        };
        let end = source.floor_char_boundary(32 - suffix.len());
        let name = format!("{}{suffix}", source[..end].trim_end());
        if !profiles.iter().any(|profile| profile.name == name) {
            return name;
        }
    }
    unreachable!("The catalog has a bounded number of profiles");
}

pub fn key(slot: u8, revision: u32) -> Vec<u8> {
    let mut data = vec![slot];
    data.extend(revision.to_le_bytes());
    data
}

struct Decoder<'a>(&'a [u8]);

impl<'a> Decoder<'a> {
    fn take(&mut self, n: usize) -> Result<&'a [u8], String> {
        let (bytes, remaining) = self.0.split_at_checked(n).ok_or("Truncated profile")?;
        self.0 = remaining;
        Ok(bytes)
    }

    fn byte(&mut self) -> Result<u8, String> {
        Ok(self.take(1)?[0])
    }

    fn word(&mut self) -> Result<u16, String> {
        Ok(u16::from_le_bytes(self.take(2)?.try_into().unwrap()))
    }

    fn float(&mut self) -> Result<f32, String> {
        Ok(f32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn learned_profiles_match_c_and_keep_signed_caps() {
        let mut bytes: Vec<_> =
            include_str!("../../exoskeleton_controller/tests/mobile_profile_learned_vector.txt")
                .split_whitespace()
                .map(|byte| u8::from_str_radix(byte, 16).unwrap())
                .collect();
        for kind in 1..=7 {
            bytes[0] = 3 + kind;
            let mut profile = Profile {
                name: "Learned".into(),
                double: true,
                detector: kind,
                flexion_maximum: 30,
                extension_minimum: -20,
                resend_enabled: true,
                ..Profile::default()
            };
            let mut encoded = bytes.clone();
            if kind >= 6 {
                encoded[0] = kind + 7;
                encoded.extend(500u16.to_le_bytes());
                encoded.extend(500u16.to_le_bytes());
                encoded.push(0);
                for value in [400u16, 700, 700, 400] {
                    encoded.extend(value.to_le_bytes());
                }
            }
            assert_eq!(profile.encode().unwrap(), encoded);
            assert_eq!(Profile::decode(&bytes).unwrap(), profile);
            assert!(Profile::decode(&bytes[..bytes.len() - 1]).is_err());
            profile.extension_minimum = 20;
            assert!(profile.encode().is_err());
            profile.extension_minimum = -20;
            profile.flexion_maximum = -30;
            assert!(profile.encode().is_err());
        }
    }

    #[test]
    fn dual_profiles_roundtrip_with_trained_thresholds() {
        for kind in 8..=11 {
            let mut profile = Profile {
                name: "Dual".into(),
                double: true,
                ..Profile::default()
            };
            profile.set_detector(kind);
            assert_eq!(profile.extension_confidence, 250);
            assert_eq!(profile.flexion_confidence, 400);
            let bytes = profile.encode().unwrap();
            assert_eq!(bytes[0], kind + 7);
            assert_eq!(Profile::decode(&bytes).unwrap(), profile);
            assert!(Profile::decode(&bytes[..bytes.len() - 1]).is_err());
        }
    }

    #[test]
    fn directional_confidence_matches_firmware_and_preserves_legacy_defaults() {
        let bytes: Vec<_> =
            include_str!("../../exoskeleton_controller/tests/mobile_profile_confidence_vector.txt")
                .split_whitespace()
                .map(|byte| u8::from_str_radix(byte, 16).unwrap())
                .collect();
        let mut profile = Profile::decode(&bytes).unwrap();
        assert_eq!(profile.detector, 7);
        assert_eq!(profile.flexion_confidence, 700);
        assert_eq!(profile.extension_confidence, 650);
        assert_eq!(
            Profile::decode(&profile.encode().unwrap()).unwrap(),
            profile
        );
        assert!(Profile::decode(&bytes[..bytes.len() - 1]).is_err());
        profile.flexion_confidence = 1000;
        assert!(profile.encode().is_err());
    }

    #[test]
    fn angle_confidence_roundtrips_and_rejects_invalid_endpoints() {
        let bytes: Vec<_> = include_str!(
            "../../exoskeleton_controller/tests/mobile_profile_angle_confidence_vector.txt"
        )
        .split_whitespace()
        .map(|byte| u8::from_str_radix(byte, 16).unwrap())
        .collect();
        let mut profile = Profile::decode(&bytes).unwrap();
        assert_eq!(profile.detector, 7);
        assert!(profile.angle_confidence);
        assert_eq!(profile.flexion_confidence_zero, 400);
        assert_eq!(profile.flexion_confidence_maximum, 700);
        assert_eq!(profile.extension_confidence_zero, 700);
        assert_eq!(profile.extension_confidence_maximum, 400);
        assert_eq!(profile.encode().unwrap(), bytes);
        assert!(Profile::decode(&bytes[..bytes.len() - 1]).is_err());
        profile.extension_confidence_maximum = 1000;
        assert!(profile.encode().is_err());
        let mut bad = bytes;
        bad[24] = 2;
        assert!(Profile::decode(&bad).is_err());
    }

    #[test]
    fn duplicate_names_avoid_collisions_and_fit_utf8_limit() {
        let source = "é".repeat(16);
        let first = duplicate_name(&source, &[]);
        assert!(first.ends_with(" Copy"));
        validate_name(&first).unwrap();
        let occupied = Summary {
            detector: 0,
            double: false,
            slot: 2,
            revision: 1,
            name: first,
        };
        let second = duplicate_name(&source, &[occupied]);
        assert!(second.ends_with(" Copy 2"));
        validate_name(&second).unwrap();
    }

    #[test]
    fn weighted_blend_matches_c_fixture_and_rejects_invalid_sources() {
        let bytes: Vec<_> =
            include_str!("../../exoskeleton_controller/tests/mobile_profile_blend_vector.txt")
                .split_whitespace()
                .map(|byte| u8::from_str_radix(byte, 16).unwrap())
                .collect();
        let mut profile = Profile::decode(&bytes).unwrap();
        assert_eq!(profile.detector, BLEND_DETECTOR);
        assert_eq!((profile.blend_a, profile.blend_b), (10, 9));
        assert_eq!((profile.blend_weight_a, profile.blend_weight_b), (250, 750));
        assert_eq!(profile.encode().unwrap(), bytes);
        assert!(Profile::decode(&bytes[..bytes.len() - 1]).is_err());
        profile.blend_a = 3;
        assert!(profile.encode().is_err());
        profile.blend_a = profile.blend_b;
        assert!(profile.encode().is_err());
        profile.blend_a = 10;
        profile.blend_weight_a = 0;
        profile.blend_weight_b = 0;
        assert!(profile.encode().is_err());
        profile.blend_weight_b = 1001;
        assert!(profile.encode().is_err());
        profile.blend_weight_b = 1000;
        assert!(profile.encode().is_ok());
        assert_eq!(MAX_PROFILES, 128);
    }

    #[test]
    fn profile_roundtrip_and_unidirectional_validation() {
        let mut profile = Profile {
            name: "EMG 1".into(),
            board: 1,
            inputs: [
                Input::default(),
                Input {
                    notches: vec![Notch::default(); 8],
                    ignored: vec![[50., 70.]; 16],
                    minimum_velocity: -5,
                    maximum_velocity: -30,
                    ..Input::default()
                },
            ],
            ..Profile::default()
        };
        let data = profile.encode().unwrap();
        assert_eq!(Profile::decode(&data).unwrap(), profile);
        assert!(Profile::decode(&data[..data.len() - 1]).is_err());
        profile.inputs[1].maximum_velocity = 30;
        assert!(profile.encode().is_err());
    }

    #[test]
    fn rust_profile_matches_firmware_fixture() {
        let bytes: Vec<_> =
            include_str!("../../exoskeleton_controller/tests/mobile_profile_vector.txt")
                .split_whitespace()
                .map(|byte| u8::from_str_radix(byte, 16).unwrap())
                .collect();
        let profile = Profile {
            name: "Test profile".into(),
            board: 1,
            inputs: [
                Input::default(),
                Input {
                    notches: vec![Notch::default()],
                    ignored: vec![[50., 70.]],
                    minimum_velocity: -10,
                    maximum_velocity: -30,
                    ..Input::default()
                },
            ],
            ..Profile::default()
        };
        assert_eq!(Profile::decode(&bytes).unwrap(), profile);
        let enabled = Profile {
            resend_enabled: true,
            ..profile.clone()
        };
        let resend_bytes: Vec<_> =
            include_str!("../../exoskeleton_controller/tests/mobile_profile_resend_vector.txt")
                .split_whitespace()
                .map(|byte| u8::from_str_radix(byte, 16).unwrap())
                .collect();
        assert_eq!(enabled.encode().unwrap(), resend_bytes);
        assert_eq!(Profile::decode(&resend_bytes).unwrap(), enabled);
        let disabled_custom = Profile {
            resend_ms: 2500,
            ..profile
        };
        assert_eq!(
            Profile::decode(&disabled_custom.encode().unwrap()).unwrap(),
            disabled_custom
        );
    }

    #[test]
    fn double_profile_keeps_independent_inputs_and_rejects_bad_directions() {
        let fixture: Vec<_> =
            include_str!("../../exoskeleton_controller/tests/mobile_profile_double_vector.txt")
                .split_whitespace()
                .map(|byte| u8::from_str_radix(byte, 16).unwrap())
                .collect();
        let mut profile = Profile::decode(&fixture).unwrap();
        assert!(profile.double && profile.resend_enabled);
        assert_eq!(profile.absolute_velocity_minimum, 5);
        assert_eq!((profile.inputs[0].pga, profile.inputs[1].pga), (2, 1));
        assert_eq!(profile.inputs[0].ignored, [[100., 110.]]);
        assert_eq!(profile.inputs[1].ignored, [[50., 70.]]);
        assert_eq!(profile.encode().unwrap(), fixture);
        profile.inputs.swap(0, 1);
        assert!(profile.encode().is_ok());
        profile.inputs[0].minimum_velocity = 10;
        profile.inputs[0].maximum_velocity = 30;
        assert!(profile.encode().is_err());
        profile.inputs[0].minimum_velocity = 0;
        profile.inputs[0].maximum_velocity = -30;
        assert!(profile.encode().is_err());
    }
}

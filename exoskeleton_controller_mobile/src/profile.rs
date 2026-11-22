pub const MAX_PROFILES: u8 = 16;
pub const MAX_BYTES: usize = 256;
pub const GAINS: [u8; 8] = [1, 2, 4, 8, 16, 32, 64, 128];
pub const LEGACY_VERSION: u8 = 1;
pub const VERSION: u8 = 2;
const DEFAULT_RESEND_MS: u16 = 1000;

#[derive(Clone, Debug, PartialEq)]
pub struct Summary {
    pub slot: u8,
    pub revision: u32,
    pub name: String,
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
pub struct Profile {
    pub name: String,
    pub board: u8,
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
            board: 0,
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

impl Profile {
    pub fn encode(&self) -> Result<Vec<u8>, String> {
        let name = self.name.trim();
        validate_name(name)?;
        if self.board > 1
            || !GAINS.contains(&self.amplifier)
            || !GAINS.contains(&self.pga)
            || !(33..=709).contains(&self.high_pass)
            || !(1520..=4500).contains(&self.low_pass)
        {
            return Err("Check the EMG board, gains, and hardware cutoffs".into());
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
            return Err(
                "Each ignored segment needs a lower and higher frequency in 0–500 Hz".into(),
            );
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
        let mut out = vec![VERSION, name.len() as u8];
        out.extend(name.as_bytes());
        out.extend([self.board, self.amplifier, self.pga]);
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
        out.extend(self.integration_ms.to_le_bytes());
        out.extend(self.hop.to_le_bytes());
        out.extend([self.window, u8::from(self.remove_mean)]);
        out.extend(self.maximum_angle.to_le_bytes());
        out.push(u8::from(self.resend_enabled));
        out.extend(self.resend_ms.to_le_bytes());
        Ok(out)
    }

    pub fn decode(bytes: &[u8]) -> Result<Self, String> {
        let mut data = Decoder(bytes);
        let version = data.byte()?;
        if ![LEGACY_VERSION, VERSION].contains(&version) || bytes.len() > MAX_BYTES {
            return Err("Unsupported profile format".into());
        }
        let name_len = data.byte()? as usize;
        let name = std::str::from_utf8(data.take(name_len)?)
            .map_err(|_| "Invalid profile name")?
            .to_owned();
        let board = data.byte()?;
        let amplifier = data.byte()?;
        let pga = data.byte()?;
        let high_pass = data.word()?;
        let low_pass = data.word()?;
        let mut notches = Vec::new();
        let notch_count = data.byte()?;
        if notch_count > 8 {
            return Err("Invalid notch count".into());
        }
        for _ in 0..notch_count {
            notches.push(Notch {
                frequency: data.word()?,
                width: data.word()?,
                center: data.word()? as i16,
            });
        }
        let mut ignored = Vec::new();
        let range_count = data.byte()?;
        if range_count > 16 {
            return Err("Invalid ignored segment count".into());
        }
        for _ in 0..range_count {
            ignored.push([data.float()?, data.float()?]);
        }
        let minimum_peak = data.float()?;
        let maximum_peak = data.float()?;
        let minimum_velocity = data.word()? as i16;
        let maximum_velocity = data.word()? as i16;
        let integration_ms = data.word()?;
        let hop = data.word()?;
        let window = data.byte()?;
        let remove_mean = data.byte()?;
        let maximum_angle = data.float()?;
        let (resend_enabled, resend_ms) = if version == VERSION {
            (data.byte()?, data.word()?)
        } else {
            (0, DEFAULT_RESEND_MS)
        };
        if !data.0.is_empty() || remove_mean > 1 || resend_enabled > 1 || name.trim() != name {
            return Err("Invalid profile fields".into());
        }
        let profile = Self {
            name,
            board,
            amplifier,
            pga,
            high_pass,
            low_pass,
            notches,
            ignored,
            minimum_peak,
            maximum_peak,
            minimum_velocity,
            maximum_velocity,
            integration_ms,
            hop,
            window,
            remove_mean: remove_mean != 0,
            maximum_angle,
            resend_enabled: resend_enabled != 0,
            resend_ms,
        };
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
    fn profile_roundtrip_and_unidirectional_validation() {
        let mut profile = Profile {
            name: "EMG 1".into(),
            board: 1,
            notches: vec![Notch::default(); 8],
            ignored: vec![[50., 70.]; 16],
            minimum_velocity: -5,
            maximum_velocity: -30,
            ..Profile::default()
        };
        let data = profile.encode().unwrap();
        assert_eq!(Profile::decode(&data).unwrap(), profile);
        assert!(Profile::decode(&data[..data.len() - 1]).is_err());
        profile.maximum_velocity = 30;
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
            notches: vec![Notch::default()],
            ignored: vec![[50., 70.]],
            minimum_velocity: -10,
            maximum_velocity: -30,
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
}

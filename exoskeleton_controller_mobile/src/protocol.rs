use uuid::{Uuid, uuid};
pub const SERVICE: Uuid = uuid!("7c38a100-e82d-4ec1-a271-f2186a40c005");
pub const IDENTITY: Uuid = uuid!("7c38a101-e82d-4ec1-a271-f2186a40c005");
pub const COMMAND: Uuid = uuid!("7c38a102-e82d-4ec1-a271-f2186a40c005");
pub const RESULT: Uuid = uuid!("7c38a103-e82d-4ec1-a271-f2186a40c005");
pub const STATE: Uuid = uuid!("7c38a104-e82d-4ec1-a271-f2186a40c005");
pub const MECHANICS: Uuid = uuid!("7c38a105-e82d-4ec1-a271-f2186a40c005");
pub const DYNAMICS: Uuid = uuid!("7c38a106-e82d-4ec1-a271-f2186a40c005");
pub const MODE: Uuid = uuid!("7c38a107-e82d-4ec1-a271-f2186a40c005");
pub const STREAM: Uuid = uuid!("7c38a108-e82d-4ec1-a271-f2186a40c005");

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Mode {
    #[default]
    Stopped,
    Angle,
    Auto,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Runtime {
    pub mode: Mode,
    pub slot: u8,
    pub recovering: bool,
    pub waiting_for_fft: bool,
    pub recording: bool,
    pub recording_error: bool,
    pub recording_gaps: bool,
    pub pineapple_mode: bool,
    pub revision: u32,
    pub epoch: u16,
    pub mask: u8,
    pub board: u8,
    pub applied_high_pass: f32,
    pub applied_low_pass: f32,
}

impl Runtime {
    pub fn decode(bytes: &[u8]) -> Result<Self, String> {
        if bytes.len() != 20
            || bytes[0] != 1
            || bytes[2] > crate::profile::MAX_PROFILES
            || bytes[3] > 63
            || bytes[10] > 127
            || bytes[11] > 2
        {
            return Err("Invalid mobile mode record".into());
        }
        let mode = match bytes[1] {
            0 => Mode::Stopped,
            1 => Mode::Angle,
            2 => Mode::Auto,
            _ => return Err("Unknown motor mode".into()),
        };
        let applied_high_pass = f32::from_le_bytes(bytes[12..16].try_into().unwrap());
        let applied_low_pass = f32::from_le_bytes(bytes[16..20].try_into().unwrap());
        if !applied_high_pass.is_finite() || !applied_low_pass.is_finite() {
            return Err("Invalid applied hardware cutoffs".into());
        }
        Ok(Self {
            mode,
            slot: bytes[2],
            recovering: bytes[3] & 1 != 0,
            waiting_for_fft: bytes[3] & 2 != 0,
            recording: bytes[3] & 4 != 0,
            recording_error: bytes[3] & 8 != 0,
            recording_gaps: bytes[3] & 16 != 0,
            pineapple_mode: bytes[3] & 32 != 0,
            revision: u32::from_le_bytes(bytes[4..8].try_into().unwrap()),
            epoch: u16::from_le_bytes(bytes[8..10].try_into().unwrap()),
            mask: bytes[10],
            board: bytes[11],
            applied_high_pass,
            applied_low_pass,
        })
    }
}

#[derive(Clone, Copy, Default, Debug)]
pub struct State {
    pub bluetooth: bool,
    pub holding: bool,
    pub calibrated: bool,
    pub fault: bool,
    pub measured: f32,
    pub target: f32,
    pub velocity: f32,
}
impl State {
    pub fn decode(bytes: &[u8]) -> Result<Self, String> {
        if bytes.len() != 20 || bytes[0] != 1 || bytes[1] > 1 || bytes[2] & !3 != 0 || bytes[3] > 1
        {
            return Err("Incompatible BLE state record".into());
        }
        let float = |n| f32::from_le_bytes(bytes[n..n + 4].try_into().unwrap());
        let state = Self {
            bluetooth: bytes[1] != 0,
            holding: bytes[2] & 1 != 0,
            calibrated: bytes[2] & 2 != 0,
            fault: bytes[3] != 0,
            measured: float(4),
            target: float(8),
            velocity: float(12),
        };
        if ![state.measured, state.target, state.velocity]
            .iter()
            .all(|v| v.is_finite())
        {
            return Err("Non-finite BLE state".into());
        }
        Ok(state)
    }
}
pub fn identity(bytes: &[u8]) -> Result<String, String> {
    if bytes.len() != 8 || bytes[0] != 1 || bytes[7] != 0xC5 {
        return Err("Not a compatible EC5 controller".into());
    }
    Ok(bytes[1..7].iter().map(|b| format!("{b:02X}")).collect())
}
pub fn command(operation: u8, id: u16, payload: &[u8]) -> Result<Vec<u8>, String> {
    let length = match operation {
        1 | 7 | 8 | 12 => 0,
        2 => 8,
        3 => 5,
        4 => 16,
        5 => 4,
        6 => 1,
        9 => 3,
        10 => 7,
        11 if (3..=16).contains(&payload.len()) => payload.len(),
        13 => 5,
        14 => 6,
        15 => 14,
        16 => 13,
        17 => 4,
        18 => 9,
        19 => 0,
        20 => 1,
        _ => return Err("Unknown BLE operation".into()),
    };
    if payload.len() != length {
        return Err("Invalid BLE command size".into());
    }
    let mut bytes = vec![1, operation];
    bytes.extend(id.to_le_bytes());
    bytes.extend(payload);
    Ok(bytes)
}
pub fn floats(values: &[f32]) -> Vec<u8> {
    values.iter().flat_map(|v| v.to_le_bytes()).collect()
}

pub fn validate_settings(s: &[f32; 8]) -> Result<(), String> {
    if !s.iter().all(|value| value.is_finite())
        || !(0.01..=1000.).contains(&s[0])
        || ![-1., 1.].contains(&s[1])
        || s[2] < -180.
        || s[3] > 180.
        || s[2] >= s[3]
        || s[4] <= 0.
        || s[4] > 50.
        || s[5] <= 0.
        || s[5] > 720.
        || s[6] <= 0.
        || s[6] > 10000.
        || !(0.0..=10.).contains(&s[7])
    {
        return Err(
            "Invalid angle settings: check ratio, direction, limits and positive dynamics".into(),
        );
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn runtime_accepts_confidence_subscription_without_accepting_unknown_bits() {
        let mut bytes = [0; 20];
        bytes[0] = 1;
        bytes[1] = 2;
        bytes[10] = 64;
        assert_eq!(Runtime::decode(&bytes).unwrap().mask, 64);
        bytes[10] = 127;
        assert!(Runtime::decode(&bytes).is_ok());
        bytes[10] = 128;
        assert!(Runtime::decode(&bytes).is_err());
    }
    #[test]
    fn pineapple_mode_has_a_live_command_and_device_reported_state() {
        assert_eq!(command(20, 3, &[1]).unwrap(), [1, 20, 3, 0, 1]);
        assert_eq!(command(20, 4, &[0]).unwrap(), [1, 20, 4, 0, 0]);
        assert!(command(20, 5, &[]).is_err());
        let mut bytes = [0; 20];
        bytes[0] = 1;
        bytes[1] = 2;
        bytes[3] = 32;
        assert!(Runtime::decode(&bytes).unwrap().pineapple_mode);
        bytes[3] = 0;
        assert!(!Runtime::decode(&bytes).unwrap().pineapple_mode);
        bytes[3] = 64;
        assert!(Runtime::decode(&bytes).is_err());
    }
    #[test]
    fn runtime_accepts_saved_slot_128_and_rejects_special_or_out_of_range_slots() {
        let mut bytes = [0; 20];
        bytes[0] = 1;
        bytes[1] = 2;
        bytes[2] = 128;
        assert!(Runtime::decode(&bytes).is_ok());
        bytes[2] = 129;
        assert!(Runtime::decode(&bytes).is_err());
        bytes[2] = crate::profile::ACTIVE_PROFILE_SLOT;
        assert!(Runtime::decode(&bytes).is_err());
    }
    #[test]
    fn commands_fit_minimum_att_and_identity_is_strict() {
        assert!(validate_settings(&[1., 1., 0., 120., 40., 720., 7200., 0.5]).is_ok());
        assert!(validate_settings(&[1., 1., 0., 120., 40., 721., 7200., 0.5]).is_err());
        assert!(validate_settings(&[1., 1., 0., 120., 2., 10., 30., 1.]).is_ok());
        assert!(validate_settings(&[1., 1., 120., 0., 2., 10., 30., 1.]).is_err());
        assert!(validate_settings(&[1., 0., 0., 120., 2., 10., 30., 1.]).is_err());
        assert_eq!(
            command(4, 0x1234, &floats(&[2., 10., 30., 1.]))
                .unwrap()
                .len(),
            20
        );
        assert_eq!(&command(7, 0x1234, &[]).unwrap(), &[1, 7, 0x34, 0x12]);
        assert!(command(5, 1, &[]).is_err());
        assert!(identity(&[1, 1, 2, 3, 4, 5, 6, 0xC5]).is_ok());
        assert!(identity(&[1, 1, 2, 3, 4, 5, 6, 0]).is_err());
    }
    #[test]
    fn state_rejects_truncation_and_non_finite_values() {
        let mut bytes = [0; 20];
        bytes[0] = 1;
        assert!(State::decode(&bytes).is_ok());
        assert!(State::decode(&bytes[..19]).is_err());
        bytes[4..8].copy_from_slice(&f32::NAN.to_le_bytes());
        assert!(State::decode(&bytes).is_err());
    }
}

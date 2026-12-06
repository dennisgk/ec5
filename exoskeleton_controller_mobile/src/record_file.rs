use crate::profile::Profile;
use std::{
    fs::{self, File},
    io::{BufReader, BufWriter, Read, Seek, SeekFrom, Write},
    path::Path,
};

pub const HEADER_SIZE: usize = 80;
pub const ITEM_SIZE: usize = 24;

pub enum DownloadChunk<'a> {
    Data(&'a [u8]),
    Skip,
    Gap,
}

pub fn download_chunk(
    packet: &[u8],
    id: u32,
    offset: u32,
    size: u32,
) -> Result<DownloadChunk<'_>, String> {
    if packet.len() <= 10 || !packet.starts_with(&[2, 16]) {
        return Ok(DownloadChunk::Skip);
    }
    let packet_id = dword(packet, 2);
    let packet_offset = dword(packet, 6);
    if packet_id != id || packet_offset < offset {
        return Ok(DownloadChunk::Skip);
    }
    if packet_offset > offset {
        return Ok(DownloadChunk::Gap);
    }
    let bytes = &packet[10..];
    if bytes.len() as u64 + u64::from(offset) > u64::from(size) {
        return Err("SD download exceeded the advertised file size".into());
    }
    Ok(DownloadChunk::Data(bytes))
}

pub fn crc32(mut crc: u32, bytes: &[u8]) -> u32 {
    crc = !crc;
    for byte in bytes {
        crc ^= u32::from(*byte);
        for _ in 0..8 {
            crc = (crc >> 1) ^ if crc & 1 != 0 { 0xedb88320 } else { 0 };
        }
    }
    !crc
}

fn word(bytes: &[u8], offset: usize) -> u16 {
    u16::from_le_bytes(bytes[offset..offset + 2].try_into().unwrap())
}
fn dword(bytes: &[u8], offset: usize) -> u32 {
    u32::from_le_bytes(bytes[offset..offset + 4].try_into().unwrap())
}
fn time(bytes: &[u8], offset: usize) -> u64 {
    u64::from_le_bytes(bytes[offset..offset + 8].try_into().unwrap())
}

pub fn export(directory: &Path, id: u32) -> Result<(), String> {
    export_inner(directory, id).map_err(|error| {
        format!(
            "SD recording export failed: {error}. Downloaded bytes remain in {}",
            directory.display()
        )
    })
}

fn export_inner(directory: &Path, id: u32) -> Result<(), Box<dyn std::error::Error>> {
    let mut input = BufReader::new(File::open(directory.join("recording.part"))?);
    let size = input.get_ref().metadata()?.len();
    let mut header = [0u8; HEADER_SIZE];
    input.read_exact(&mut header)?;
    let profile_size = usize::from(word(&header, 14));
    let version = word(&header, 8);
    let data_start = HEADER_SIZE + profile_size;
    if &header[..8] != b"EC5REC01"
        || !matches!(version, 1 | 2)
        || (version == 2 && dword(&header, 28) != 1)
        || word(&header, 12) != ITEM_SIZE as u16
        || dword(&header, 16) != id
        || !(1..=crate::profile::MAX_BYTES).contains(&profile_size)
        || usize::from(word(&header, 10)) != data_start
        || size < data_start as u64
        || !(size - data_start as u64).is_multiple_of(ITEM_SIZE as u64)
    {
        return Err("Invalid or truncated recording file layout".into());
    }
    if dword(&header, 56) != 1 {
        return Err("Recording was not finalized (power loss or SD write failure)".into());
    }
    let mut profile_bytes = vec![0; profile_size];
    input.read_exact(&mut profile_bytes)?;
    let profile = Profile::decode(&profile_bytes)?;
    if !profile.double {
        return Err("Recording profile is not Double EMG".into());
    }
    let start = time(&header, 32);
    let mut crc = crc32(0, &profile_bytes);
    let mut manual = Vec::<(u64, i8)>::new();
    let mut item = [0u8; ITEM_SIZE];
    let items = (size - data_start as u64) / ITEM_SIZE as u64;
    for _ in 0..items {
        input.read_exact(&mut item)?;
        crc = crc32(crc, &item);
        if time(&item, 4) < start || item[0] > 1 || (item[0] == 0 && item[1] > 1) {
            return Err("Invalid sample type, board or timestamp".into());
        }
        if item[0] == 1 {
            let step = item[2] as i8;
            if !(-4..=4).contains(&step) {
                return Err("Invalid manual value".into());
            }
            manual.push((time(&item, 4), step));
        }
    }
    if crc != dword(&header, 60) {
        return Err("Recording checksum mismatch; retry download".into());
    }
    manual.sort_by_key(|p| p.0);
    input.seek(SeekFrom::Start(data_start as u64))?;
    let mut csv = BufWriter::new(File::create(directory.join("samples.csv"))?);
    writeln!(
        csv,
        "kind,device_time_us,elapsed_us,emg,sequence,raw_count,millivolts,manual_value,host_input_elapsed_us,missing_before"
    )?;
    let mut sequences = [None::<u32>; 2];
    for _ in 0..items {
        input.read_exact(&mut item)?;
        let timestamp = time(&item, 4);
        let elapsed = timestamp - start;
        if item[0] == 1 {
            writeln!(
                csv,
                "manual,{timestamp},{elapsed},,,,,{},{},",
                f32::from(item[2] as i8) / 4.,
                time(&item, 12)
            )?;
        } else {
            let board = usize::from(item[1]);
            let sequence = dword(&item, 12);
            let missing =
                sequences[board].map_or(0, |last| sequence.wrapping_sub(last).saturating_sub(1));
            sequences[board] = Some(sequence);
            let raw = dword(&item, 16) as i32;
            let mv = f64::from(raw) * 2048. / (8388608. * f64::from(profile.inputs[board].pga));
            let index = manual.partition_point(|p| p.0 <= timestamp);
            let value = manual
                .get(index.saturating_sub(1))
                .map_or(0., |p| f32::from(p.1) / 4.);
            writeln!(
                csv,
                "emg,{timestamp},{elapsed},{board},{sequence},{raw},{mv:.9},{value},,{missing}"
            )?;
        }
    }
    csv.flush()?;
    let clock_note = if version == 2 {
        "All recording start/end, EMG and manual timestamps use the same boot-calibrated LP acquisition clock. The preview uses this device timeline, not a host stopwatch. Host Unix time is only a reference to the Start request, not an exact mapping of acquisition timestamps to UTC."
    } else {
        "WARNING: legacy version-1 recordings mixed the LP acquisition clock with esp_timer for manual/start timestamps. Their alignment is not verified and may be offset. This export cannot recover missing samples or reconstruct that unknown clock offset."
    };
    fs::write(directory.join("profile.bin"), profile_bytes)?;
    fs::write(directory.join("profile.txt"), format!("{profile:#?}\n"))?;
    fs::write(
        directory.join("README.txt"),
        format!(
            "EC5 SD recording {id:08X}\nProfile: {}\nProfile revision: {}\nDevice start us: {start}\nDevice end us: {}\nHost Start command Unix us: {}\nSD queue discarded events: {}\nSD error code: {}\n\n{clock_note}\n\nRaw signed ADC counts, acquisition timestamps and per-board sequences are preserved. mV is ADC-input differential voltage corrected for ADC PGA gain, not electrode-referred voltage. CSV rows preserve capture/queue order; sort by device_time_us when necessary.\nManual events are timestamped by the ESP32 when the BLE command is handled. Their host_input_elapsed_us also records when the app received the keystroke. Host and LP clocks are independent; their elapsed values must not be subtracted directly as a precise BLE latency measurement. 1=-1 extension, 5=0, 9=+1 contraction. BLE input latency still exists. EMG rows use the most recent manual event on the device timeline.\nThe graph preview was reduced; this file contains the SD recording. missing_before counts per-board sample sequence gaps. Queue discards include any dropped manual events. The body CRC32 was verified after download. SD stalls/power loss can still cause recording loss; neither a smooth preview nor a verified download proves that acquisition captured every ADC conversion.\n",
            profile.name,
            dword(&header, 24),
            time(&header, 40),
            time(&header, 64),
            dword(&header, 48),
            dword(&header, 52)
        ),
    )?;
    drop(input);
    fs::rename(
        directory.join("recording.part"),
        directory.join("recording.bin"),
    )?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn downloads_reject_gaps_duplicates_stale_ids_and_oversized_chunks() {
        let packet = [2, 16, 42, 0, 0, 0, 4, 0, 0, 0, 1, 2, 3];
        assert!(matches!(
            download_chunk(&packet, 42, 4, 7).unwrap(),
            DownloadChunk::Data(&[1, 2, 3])
        ));
        assert!(matches!(
            download_chunk(&packet, 42, 7, 8).unwrap(),
            DownloadChunk::Skip
        ));
        assert!(matches!(
            download_chunk(&packet, 43, 4, 7).unwrap(),
            DownloadChunk::Skip
        ));
        assert!(matches!(
            download_chunk(&packet, 42, 0, 7).unwrap(),
            DownloadChunk::Gap
        ));
        assert!(download_chunk(&packet, 42, 4, 6).is_err());
    }
    #[test]
    fn sd_file_exports_manual_events_on_the_device_clock_and_checks_crc() {
        let mut profile = Profile {
            name: "SD test".into(),
            double: true,
            ..Default::default()
        };
        profile.inputs[0].minimum_velocity = 1;
        profile.inputs[0].maximum_velocity = 2;
        profile.inputs[1].minimum_velocity = -1;
        profile.inputs[1].maximum_velocity = -2;
        let bytes = profile.encode().unwrap();
        let mut header = [0u8; HEADER_SIZE];
        header[..8].copy_from_slice(b"EC5REC01");
        header[8..10].copy_from_slice(&2u16.to_le_bytes());
        header[10..12].copy_from_slice(&((HEADER_SIZE + bytes.len()) as u16).to_le_bytes());
        header[12..14].copy_from_slice(&(ITEM_SIZE as u16).to_le_bytes());
        header[14..16].copy_from_slice(&(bytes.len() as u16).to_le_bytes());
        header[16..20].copy_from_slice(&42u32.to_le_bytes());
        header[28..32].copy_from_slice(&1u32.to_le_bytes());
        header[32..40].copy_from_slice(&1_000_000u64.to_le_bytes());
        // The independent HP clock is four seconds ahead. It is metadata only:
        // CSV alignment must exclusively use acquisition-domain timestamps.
        header[72..80].copy_from_slice(&5_000_000u64.to_le_bytes());
        header[56..60].copy_from_slice(&1u32.to_le_bytes());
        let mut body = bytes;
        let mut manual = [0; ITEM_SIZE];
        manual[0] = 1;
        manual[2] = (-3i8) as u8;
        manual[4..12].copy_from_slice(&1_001_234u64.to_le_bytes());
        manual[12..20].copy_from_slice(&1000u64.to_le_bytes());
        body.extend(manual);
        let mut sample = [0; ITEM_SIZE];
        sample[1] = 1;
        sample[4..12].copy_from_slice(&1_002_345u64.to_le_bytes());
        sample[12..16].copy_from_slice(&10u32.to_le_bytes());
        sample[16..20].copy_from_slice(&(-8388608i32).to_le_bytes());
        body.extend(sample);
        header[60..64].copy_from_slice(&crc32(0, &body).to_le_bytes());
        let path = std::env::temp_dir().join(format!("ec5-sd-test-{}", std::process::id()));
        fs::create_dir_all(&path).unwrap();
        fs::write(path.join("recording.part"), [&header[..], &body].concat()).unwrap();
        export(&path, 42).unwrap();
        let csv = fs::read_to_string(path.join("samples.csv")).unwrap();
        assert!(csv.contains("manual,1001234,1234,,,,,-0.75,1000,"));
        assert!(csv.contains("emg,1002345,2345,1,10,-8388608,-2048.000000000,-0.75,,0"));
        assert!(csv.lines().all(|line| line.split(',').count() == 10));
        assert!(
            fs::read_to_string(path.join("README.txt"))
                .unwrap()
                .contains("same boot-calibrated LP acquisition clock")
        );
        let legacy = path.join("legacy");
        fs::create_dir_all(&legacy).unwrap();
        let mut old_header = header;
        old_header[8..10].copy_from_slice(&1u16.to_le_bytes());
        fs::write(
            legacy.join("recording.part"),
            [&old_header[..], &body].concat(),
        )
        .unwrap();
        export(&legacy, 42).unwrap();
        assert!(
            fs::read_to_string(legacy.join("README.txt"))
                .unwrap()
                .contains("alignment is not verified")
        );
        let mut corrupt = [&header[..], &body].concat();
        *corrupt.last_mut().unwrap() ^= 1;
        fs::write(path.join("recording.part"), corrupt).unwrap();
        assert!(export(&path, 42).unwrap_err().contains("checksum"));
        fs::remove_dir_all(path).unwrap();
    }
}

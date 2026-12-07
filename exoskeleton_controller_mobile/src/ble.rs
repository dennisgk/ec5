use crate::profile::{self, Profile, Summary};
use crate::protocol::{self, Runtime, State};
use crate::signals::{Assembly, Batch};
use btleplug::{
    api::{
        Central, Characteristic, Manager as _, Peripheral as _, ScanFilter, ValueNotification,
        WriteType,
    },
    platform::{Manager, Peripheral},
};
use crossbeam_channel::{Receiver, Sender, bounded};
use futures::StreamExt;
use std::{
    collections::{BTreeMap, VecDeque},
    io::Write,
    path::PathBuf,
    time::{Duration, Instant, SystemTime, UNIX_EPOCH},
};
use tokio::sync::{mpsc, watch};

#[derive(Clone, Debug)]
pub struct Device {
    pub key: String,
    pub name: String,
}
pub enum Work {
    Scan,
    Connect(String),
    Disconnect,
    Command(u8, Vec<u8>),
    ListProfiles,
    StartRecording(u8, u32),
    StopRecording,
    ManualRecording {
        id: u32,
        step: i8,
        host_elapsed_us: u64,
    },
    FindRecording,
    DownloadRecording(u32, String),
    ReadProfile(u8, u32),
    DuplicateProfile {
        slot: u8,
        revision: u32,
        name: String,
    },
    SaveProfile {
        slot: u8,
        revision: u32,
        profile: Profile,
    },
    Configure {
        ratio: f32,
        direction: i8,
        minimum: f32,
        maximum: f32,
        dynamics: [f32; 4],
    },
}
pub enum Event {
    Devices(Vec<Device>),
    Connected(String),
    Settings([f32; 8]),
    Disconnected,
    State(State),
    Runtime(Runtime),
    Profiles(Vec<Summary>),
    ProfileLoaded(Summary, Profile),
    ProfileSaved(Summary, Profile),
    RecordingStarted(u16, u64, u32),
    RecordingStopped,
    ManualRecorded(u32, i8, u64),
    RecordingAvailable(u32, u32, u8, bool, u32),
    DownloadProgress(u32, u32),
    RecordingDownloaded(PathBuf),
    DetectorTiming(String),
    Error(String),
    Done,
}
pub struct Ble {
    requests: mpsc::Sender<Work>,
    target: watch::Sender<Option<f32>>,
    stop: watch::Sender<u64>,
    pub events: Receiver<Event>,
    pub samples: Receiver<Batch>,
}
impl Ble {
    pub fn new() -> Self {
        let (requests, jobs) = mpsc::channel(16);
        let (target, targets) = watch::channel(None);
        let (stop, stops) = watch::channel(0);
        let (events, received) = bounded(64);
        let (samples, sample_rx) = bounded(256);
        std::thread::spawn(move || {
            match tokio::runtime::Builder::new_multi_thread()
                .enable_all()
                .build()
            {
                Ok(runtime) => runtime.block_on(worker(jobs, targets, stops, events, samples)),
                Err(error) => {
                    let _ = events.try_send(Event::Error(error.to_string()));
                }
            }
        });
        Self {
            requests,
            target,
            stop,
            events: received,
            samples: sample_rx,
        }
    }
    pub fn send(&self, work: Work) -> Result<(), String> {
        if matches!(&work, Work::Command(7, data) if data.is_empty()) {
            self.target.send_replace(None);
            self.stop
                .send_modify(|generation| *generation = generation.wrapping_add(1));
            return Ok(());
        }
        self.requests
            .try_send(work)
            .map_err(|_| "Bluetooth command queue is busy".into())
    }
    pub fn target(&self, degrees: f32) {
        self.target.send_replace(Some(degrees));
    }
}
struct Link {
    peripheral: Peripheral,
    command: Characteristic,
    notifications:
        std::pin::Pin<Box<dyn futures::Stream<Item = btleplug::api::ValueNotification> + Send>>,
    next_id: u16,
    assembly: Assembly,
    samples: Sender<Batch>,
    stop: watch::Receiver<u64>,
    download_packets: VecDeque<Vec<u8>>,
}
impl Link {
    fn forward(&mut self, notification: &ValueNotification, events: &Sender<Event>) {
        if notification.uuid == protocol::STREAM && notification.value.starts_with(&[2, 16]) {
            if self.download_packets.len() < 64 {
                self.download_packets.push_back(notification.value.clone());
            }
        } else if notification.uuid == protocol::STATE {
            if let Ok(state) = State::decode(&notification.value) {
                let _ = events.try_send(Event::State(state));
            }
        } else if notification.uuid == protocol::MODE {
            if let Ok(state) = Runtime::decode(&notification.value) {
                let _ = events.try_send(Event::Runtime(state));
            }
        } else if notification.uuid == protocol::STREAM
            && let Some(batch) = self.assembly.push(&notification.value)
        {
            let _ = self.samples.try_send(batch);
        }
    }

    async fn send(
        &mut self,
        operation: u8,
        payload: &[u8],
        events: &Sender<Event>,
    ) -> Result<Vec<u8>, String> {
        self.next_id = self
            .next_id
            .checked_add(1)
            .ok_or("BLE command IDs exhausted; reconnect")?;
        let id = self.next_id;
        let bytes = protocol::command(operation, id, payload)?;
        let mut stop = self.stop.clone();
        let exchange = tokio::time::timeout(
            Duration::from_secs(if matches!(operation, 12 | 15) { 10 } else { 3 }),
            self.exchange_result(&bytes, operation, id, events),
        );
        let result = if operation == 7 {
            exchange.await
        } else {
            tokio::select! {
                biased;
                _ = stop.changed() => return Err("Command interrupted by Stop".into()),
                result = exchange => result,
            }
        };
        result.map_err(|_| {
            "BLE command result timed out; read current state before retrying".to_owned()
        })?
    }

    async fn exchange_result(
        &mut self,
        bytes: &[u8],
        operation: u8,
        id: u16,
        events: &Sender<Event>,
    ) -> Result<Vec<u8>, String> {
        self.peripheral
            .write(&self.command, bytes, WriteType::WithResponse)
            .await
            .map_err(|e| e.to_string())?;
        while let Some(notification) = self.notifications.next().await {
            if notification.uuid != protocol::RESULT {
                self.forward(&notification, events);
                continue;
            }
            let result = notification.value;
            if !(5..=20).contains(&result.len()) || result[0] != 1 {
                return Err("Invalid BLE command result".into());
            }
            if u16::from_le_bytes([result[2], result[3]]) != id {
                continue;
            }
            if result[1] != operation {
                return Err("BLE response operation mismatch".into());
            }
            if result[4] == 0 {
                return Ok(result[5..].to_vec());
            }
            let reason = match result[4] {
                1 => "Invalid settings, profile name already in use, or malformed request",
                3 => "EMG 0 did not pass configuration readback",
                4 => "EMG 1 did not pass configuration readback",
                5 => "Both EMG boards failed configuration readback",
                6 => "Not ready: stop the active mode, and calibrate before enabling motion",
                7 => "Motor/CAN fault",
                10 => "EMG acquisition core is unavailable",
                12 => "Request canceled or profile changed. Refresh the profile list",
                13 => "Bluetooth does not own control",
                14 => "SD card unavailable or recording/profile I/O failed",
                _ => "Controller rejected command",
            };
            return Err(format!("{reason} (code {})", result[4]));
        }
        Err("Bluetooth connection closed; onboard mode remains active".into())
    }

    async fn profile_bytes(
        &mut self,
        id: u8,
        full: bool,
        events: &Sender<Event>,
    ) -> Result<Vec<u8>, String> {
        let mut blob = Vec::new();
        let mut expected = None;
        loop {
            let offset = (blob.len() as u16).to_le_bytes();
            let reply = self.send(9, &[id, offset[0], offset[1]], events).await?;
            if reply.len() < 3 {
                return Err("Empty profile chunk".into());
            }
            let size = u16::from_le_bytes([reply[0], reply[1]]) as usize;
            if !(7..=profile::MAX_BYTES + 4).contains(&size)
                || expected.is_some_and(|n| n != size)
                || blob.len() + reply.len() - 2 > size
            {
                return Err("Invalid profile chunk length".into());
            }
            expected = Some(size);
            blob.extend_from_slice(&reply[2..]);
            if blob.len() == size
                || (!full && blob.len() >= 6 && blob.len() >= 6 + blob[5] as usize)
            {
                return Ok(blob);
            }
        }
    }

    async fn list_profiles(&mut self, events: &Sender<Event>) -> Result<(), String> {
        let reply = self.send(8, &[], events).await?;
        if reply.len() != 1 || reply[0] > profile::MAX_PROFILES {
            return Err("Invalid profile count".into());
        }
        let mut profiles = Vec::with_capacity(reply[0] as usize);
        for slot in 1..=reply[0] {
            let bytes = self.profile_bytes(slot, false, events).await?;
            profiles.push(profile_summary(slot, &bytes)?);
        }
        let _ = events.try_send(Event::Profiles(profiles));
        Ok(())
    }

    async fn load_profile(
        &mut self,
        slot: u8,
        revision: u32,
        events: &Sender<Event>,
    ) -> Result<(), String> {
        let (summary, profile) = self.read_saved_profile(slot, revision, events).await?;
        let _ = events.try_send(Event::ProfileLoaded(summary, profile));
        Ok(())
    }

    async fn read_saved_profile(
        &mut self,
        slot: u8,
        revision: u32,
        events: &Sender<Event>,
    ) -> Result<(Summary, Profile), String> {
        let bytes = self.profile_bytes(slot, true, events).await?;
        let summary = profile_summary(slot, &bytes)?;
        if summary.revision != revision {
            return Err("Profile changed. Refresh the profile list".into());
        }
        Ok((summary, Profile::decode(&bytes[4..])?))
    }

    async fn save_profile(
        &mut self,
        slot: u8,
        revision: u32,
        profile: Profile,
        events: &Sender<Event>,
    ) -> Result<(), String> {
        let data = profile.encode()?;
        let mut begin = profile::key(slot, revision);
        begin.extend((data.len() as u16).to_le_bytes());
        self.send(10, &begin, events).await?;
        for (index, bytes) in data.chunks(14).enumerate() {
            let mut part = ((index * 14) as u16).to_le_bytes().to_vec();
            part.extend(bytes);
            self.send(11, &part, events).await?;
        }
        let result = self.send(12, &[], events).await?;
        if result.len() != 5
            || !(1..=profile::MAX_PROFILES).contains(&result[0])
            || (slot != 0 && slot != result[0])
        {
            return Err("Invalid profile commit result".into());
        }
        let saved = Summary {
            slot: result[0],
            revision: u32::from_le_bytes(result[1..].try_into().unwrap()),
            name: profile.name.trim().to_owned(),
            double: profile.double,
            detector: profile.detector,
        };
        let _ = events.try_send(Event::ProfileSaved(saved, profile));
        Ok(())
    }
}

fn profile_summary(slot: u8, bytes: &[u8]) -> Result<Summary, String> {
    if bytes.len() < 6 || !profile::supports_version(bytes[4]) {
        return Err("Invalid profile header".into());
    }
    let revision = u32::from_le_bytes(bytes[..4].try_into().unwrap());
    let name = std::str::from_utf8(
        bytes
            .get(6..6 + bytes[5] as usize)
            .ok_or("Truncated profile name")?,
    )
    .map_err(|_| "Invalid UTF-8 profile name")?;
    profile::validate_name(name)?;
    Ok(Summary {
        slot,
        revision,
        name: name.into(),
        double: bytes[4] >= 3,
        detector: bytes[4].saturating_sub(if bytes[4] >= 13 {
            7
        } else if bytes[4] >= 11 {
            5
        } else {
            3
        }),
    })
}

async fn connect(
    peripheral: Peripheral,
    samples: Sender<Batch>,
    stop: watch::Receiver<u64>,
) -> Result<(Link, String, State, Runtime, [f32; 8]), String> {
    let result = async {
        peripheral.connect().await.map_err(|e| e.to_string())?;
        peripheral
            .discover_services()
            .await
            .map_err(|e| e.to_string())?;
        if !peripheral
            .services()
            .iter()
            .any(|s| s.uuid == protocol::SERVICE)
        {
            return Err("Selected device is not an EC5 controller".into());
        }
        let characteristics = peripheral.characteristics();
        let get = |id| {
            characteristics
                .iter()
                .find(|c| c.uuid == id && c.service_uuid == protocol::SERVICE)
                .cloned()
                .ok_or_else(|| "Incomplete EC5 BLE service".to_owned())
        };
        let identity = peripheral
            .read(&get(protocol::IDENTITY)?)
            .await
            .map_err(|e| e.to_string())?;
        let name = protocol::identity(&identity)?;
        let command = get(protocol::COMMAND)?;
        let notifications = peripheral
            .notifications()
            .await
            .map_err(|e| e.to_string())?;
        peripheral
            .subscribe(&get(protocol::RESULT)?)
            .await
            .map_err(|e| e.to_string())?;
        peripheral
            .subscribe(&get(protocol::STATE)?)
            .await
            .map_err(|e| e.to_string())?;
        let mode = get(protocol::MODE)?;
        peripheral
            .subscribe(&mode)
            .await
            .map_err(|e| e.to_string())?;
        peripheral
            .subscribe(&get(protocol::STREAM)?)
            .await
            .map_err(|e| e.to_string())?;
        let runtime = Runtime::decode(&peripheral.read(&mode).await.map_err(|e| e.to_string())?)?;
        let state = State::decode(
            &peripheral
                .read(&get(protocol::STATE)?)
                .await
                .map_err(|e| e.to_string())?,
        )?;
        let mut settings = [0.; 8];
        for (index, uuid) in [protocol::MECHANICS, protocol::DYNAMICS]
            .into_iter()
            .enumerate()
        {
            let bytes = peripheral
                .read(&get(uuid)?)
                .await
                .map_err(|e| e.to_string())?;
            if bytes.len() != 16 {
                return Err("Invalid angle settings record".into());
            }
            for i in 0..4 {
                let value = f32::from_le_bytes(bytes[i * 4..i * 4 + 4].try_into().unwrap());
                if !value.is_finite() {
                    return Err("Invalid angle settings value".into());
                }
                settings[index * 4 + i] = value;
            }
        }
        protocol::validate_settings(&settings)?;
        Ok((
            Link {
                peripheral: peripheral.clone(),
                command,
                notifications,
                next_id: 0,
                assembly: Assembly::default(),
                samples,
                stop,
                download_packets: VecDeque::new(),
            },
            name,
            state,
            runtime,
            settings,
        ))
    }
    .await;
    if result.is_err() {
        let _ = peripheral.disconnect().await;
    }
    result
}

fn recording_info(bytes: &[u8]) -> Result<(u32, u32, u8, bool, u32), String> {
    if bytes.len() != 14 || bytes[9] > 1 {
        return Err("Invalid SD recording information".into());
    }
    let number = |offset| u32::from_le_bytes(bytes[offset..offset + 4].try_into().unwrap());
    let (id, size) = (number(0), number(4));
    if id == 0 || size < crate::record_file::HEADER_SIZE as u32 || size > 0x7ffff000 {
        return Err("Invalid SD recording length or identifier".into());
    }
    Ok((id, size, bytes[8], bytes[9] != 0, number(10)))
}

impl Link {
    async fn download_recording(
        &mut self,
        id: u32,
        folder: &str,
        events: &Sender<Event>,
    ) -> Result<(), String> {
        let info = self.send(17, &id.to_le_bytes(), events).await?;
        let (actual, size, _, _, _) = recording_info(&info)?;
        if actual != id {
            return Err("SD recording changed".into());
        }
        let stamp = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_micros();
        let path = PathBuf::from(folder).join(format!("recording-{id:08x}-{stamp}"));
        std::fs::create_dir_all(&path)
            .map_err(|e| format!("Cannot create download folder: {e}"))?;
        let file = std::fs::File::create(path.join("recording.part")).map_err(|e| e.to_string())?;
        let mut file = std::io::BufWriter::new(file);
        self.download_packets.clear();
        let mut offset = 0u32;
        let mut failures = 0;
        let mut progress = Instant::now();
        let mut stop = self.stop.clone();
        let transfer = async {
            while offset < size {
                let before = offset;
                let mut request = id.to_le_bytes().to_vec();
                request.extend(offset.to_le_bytes());
                request.push(32);
                self.send(18, &request, events).await?;
                let deadline = tokio::time::Instant::now() + Duration::from_secs(2);
                let mut packets = 0;
                while packets < 32 && offset < size {
                    let packet = if let Some(packet) = self.download_packets.pop_front() { packet }
                    else {
                        let notification = tokio::select! {
                            _ = stop.changed() => return Err("Download canceled by Stop; SD file is retained".into()),
                            n = tokio::time::timeout_at(deadline, self.notifications.next()) => match n {
                                Ok(Some(n)) => n,
                                Ok(None) => return Err("BLE disconnected; SD recording is retained".into()),
                                Err(_) => break,
                            },
                        };
                        if notification.uuid != protocol::STREAM || !notification.value.starts_with(&[2,16]) {
                            self.forward(&notification, events);
                            continue;
                        }
                        notification.value
                    };
                    let bytes = match crate::record_file::download_chunk(&packet, id, offset, size)? {
                        crate::record_file::DownloadChunk::Data(bytes) => bytes,
                        crate::record_file::DownloadChunk::Skip => continue,
                        crate::record_file::DownloadChunk::Gap => break,
                    };
                    file.write_all(bytes).map_err(|e| format!("Download write failed: {e}"))?;
                    offset += bytes.len() as u32;
                    packets += 1;
                }
                if offset == before {
                    failures += 1;
                    if failures >= 3 { return Err(format!("SD download stalled at {offset} / {size} bytes; retry Save data")); }
                } else { failures = 0; }
                if progress.elapsed() >= Duration::from_millis(200) || offset == size {
                    let _ = events.try_send(Event::DownloadProgress(offset, size));
                    progress = Instant::now();
                }
            }
            file.flush().map_err(|e| e.to_string())?;
            Ok::<(), String>(())
        }.await;
        let mut close = id.to_le_bytes().to_vec();
        close.extend([0; 5]);
        let _ = self.send(18, &close, events).await;
        transfer?;
        drop(file);
        crate::record_file::export(&path, id)?;
        let _ = events.try_send(Event::RecordingDownloaded(path));
        Ok(())
    }
}
async fn worker(
    mut jobs: mpsc::Receiver<Work>,
    mut targets: watch::Receiver<Option<f32>>,
    mut stops: watch::Receiver<u64>,
    events: Sender<Event>,
    samples: Sender<Batch>,
) {
    let mut devices = BTreeMap::<String, Peripheral>::new();
    let mut link: Option<Link> = None;
    let mut health = tokio::time::interval(Duration::from_secs(1));
    loop {
        // Keep transport work off the egui/main thread, including iOS permission prompts.
        let work = if let Some(active) = &mut link {
            tokio::select! {
                biased;
                changed = stops.changed() => {
                    if changed.is_err() { return; }
                    active.stop.borrow_and_update();
                    targets.borrow_and_update();
                    if let Err(error) = active.send(7, &[], &events).await {
                        let _ = events.try_send(Event::Error(error));
                    }
                    let _ = events.try_send(Event::Done);
                    continue;
                }
                job = jobs.recv() => job,
                _ = health.tick() => {
                    if !active.peripheral.is_connected().await.unwrap_or(false) {
                        link = None;
                        let _ = events.try_send(Event::Disconnected);
                    }
                    continue;
                }
                changed = targets.changed() => {
                    if changed.is_err() { return; }
                    let target = *targets.borrow_and_update();
                    if let Some(target) = target
                        && let Err(e) = active.send(5, &protocol::floats(&[target]), &events).await {
                        let _ = events.try_send(Event::Error(e));
                    }
                    continue;
                }
                notification = active.notifications.next() => {
                    match notification {
                        Some(n) => active.forward(&n, &events),
                        None => { link = None; let _ = events.try_send(Event::Disconnected); }
                    }
                    continue;
                }
            }
        } else {
            jobs.recv().await
        };
        let Some(work) = work else {
            return;
        };
        let foreground = !matches!(&work, Work::ManualRecording { .. });
        let result: Result<(), String> = match work {
            Work::Scan => {
                async {
                    let manager = Manager::new().await.map_err(|e| e.to_string())?;
                    let adapters = manager.adapters().await.map_err(|e| e.to_string())?;
                    let adapter = adapters
                        .into_iter()
                        .next()
                        .ok_or("No Bluetooth adapter; enable Bluetooth and grant permission")?;
                    adapter
                        .start_scan(ScanFilter {
                            services: vec![protocol::SERVICE],
                        })
                        .await
                        .map_err(|e| e.to_string())?;
                    tokio::time::sleep(Duration::from_secs(4)).await;
                    let result = adapter.peripherals().await;
                    let _ = adapter.stop_scan().await;
                    let peripherals = result.map_err(|e| e.to_string())?;
                    devices.clear();
                    let mut list = Vec::new();
                    for peripheral in peripherals {
                        if let Some(properties) =
                            peripheral.properties().await.map_err(|e| e.to_string())?
                        {
                            if !properties.services.contains(&protocol::SERVICE) {
                                continue;
                            }
                            let key = peripheral.id().to_string();
                            list.push(Device {
                                key: key.clone(),
                                name: properties
                                    .local_name
                                    .unwrap_or_else(|| "EC5 controller".into()),
                            });
                            devices.insert(key, peripheral);
                        }
                    }
                    let _ = events.try_send(Event::Devices(list));
                    Ok(())
                }
                .await
            }
            Work::Connect(key) => {
                if let Some(old) = link.take() {
                    let _ = old.peripheral.disconnect().await;
                }
                if let Some(peripheral) = devices.get(&key) {
                    match tokio::time::timeout(
                        Duration::from_secs(15),
                        connect(peripheral.clone(), samples.clone(), stops.clone()),
                    )
                    .await
                    {
                        Ok(Ok((new, name, state, runtime, settings))) => {
                            link = Some(new);
                            targets.borrow_and_update();
                            let _ = events.try_send(Event::Connected(name));
                            let _ = events.try_send(Event::State(state));
                            let _ = events.try_send(Event::Runtime(runtime));
                            let _ = events.try_send(Event::Settings(settings));
                            Ok(())
                        }
                        Ok(Err(e)) => Err(e),
                        Err(_) => {
                            let _ = peripheral.disconnect().await;
                            Err("Bluetooth connection timed out".into())
                        }
                    }
                } else {
                    Err("Scan and select an EC5 controller first".into())
                }
            }
            Work::Disconnect => {
                if let Some(old) = link.take() {
                    let _ = old.peripheral.disconnect().await;
                }
                let _ = events.try_send(Event::Disconnected);
                Ok(())
            }
            Work::Command(op, data) => match &mut link {
                Some(active) => active.send(op, &data, &events).await.and_then(|reply| {
                    if op == 19 {
                        if reply.len() != 14 || reply[0] > profile::MAX_DETECTOR || reply[1] > 1 {
                            return Err("Invalid detector timing response; update firmware".into());
                        }
                        let word = |offset| {
                            u32::from_le_bytes(reply[offset..offset + 4].try_into().unwrap())
                        };
                        let message = format!(
                            "Ready {} · {} frames · max DSP frame {} µs · {} resets",
                            reply[1] != 0,
                            word(2),
                            word(6),
                            word(10)
                        );
                        let _ = events.try_send(Event::DetectorTiming(message));
                    }
                    Ok(())
                }),
                None => Err("Not connected".into()),
            },
            Work::ListProfiles => match &mut link {
                Some(active) => active.list_profiles(&events).await,
                None => Err("Not connected".into()),
            },
            Work::StartRecording(slot, revision) => match &mut link {
                Some(active) => {
                    async {
                        let (_, profile) =
                            active.read_saved_profile(slot, revision, &events).await?;
                        if !profile.double || profile.detector != 0 {
                            return Err("Recording requires a Double EMG profile".into());
                        }
                        let mut key = profile::key(slot, revision);
                        key.push(1);
                        key.extend(
                            (SystemTime::now()
                                .duration_since(UNIX_EPOCH)
                                .unwrap_or_default()
                                .as_micros() as u64)
                                .to_le_bytes(),
                        );
                        let result = active.send(15, &key, &events).await?;
                        if result.len() != 14 {
                            return Err(
                                "Invalid recording acknowledgement; update EC5 firmware".into()
                            );
                        }
                        let epoch = u16::from_le_bytes(result[..2].try_into().unwrap());
                        let started = u64::from_le_bytes(result[2..10].try_into().unwrap());
                        let id = u32::from_le_bytes(result[10..].try_into().unwrap());
                        let _ = events.try_send(Event::RecordingStarted(epoch, started, id));
                        Ok(())
                    }
                    .await
                }
                None => Err("Not connected".into()),
            },
            Work::StopRecording => match &mut link {
                Some(active) => {
                    async {
                        active.send(15, &[0; 14], &events).await?;
                        let _ = events.try_send(Event::RecordingStopped);
                        Ok(())
                    }
                    .await
                }
                None => Err("Not connected".into()),
            },
            Work::ManualRecording {
                id,
                step,
                host_elapsed_us,
            } => match &mut link {
                Some(active) => {
                    async {
                        let mut data = id.to_le_bytes().to_vec();
                        data.push(step as u8);
                        data.extend(host_elapsed_us.to_le_bytes());
                        let reply = active.send(16, &data, &events).await?;
                        if reply.len() != 8 {
                            return Err("Invalid manual recording acknowledgement".into());
                        }
                        let _ = events.try_send(Event::ManualRecorded(
                            id,
                            step,
                            u64::from_le_bytes(reply.try_into().unwrap()),
                        ));
                        Ok(())
                    }
                    .await
                }
                None => Err("Not connected: manual input was not recorded".into()),
            },
            Work::FindRecording => match &mut link {
                Some(active) => {
                    async {
                        let reply = active.send(17, &[0; 4], &events).await?;
                        let (id, size, error, complete, dropped) = recording_info(&reply)?;
                        let _ = events.try_send(Event::RecordingAvailable(
                            id, size, error, complete, dropped,
                        ));
                        Ok(())
                    }
                    .await
                }
                None => Err("Not connected".into()),
            },
            Work::DownloadRecording(id, folder) => match &mut link {
                Some(active) => active.download_recording(id, &folder, &events).await,
                None => Err("Not connected".into()),
            },
            Work::ReadProfile(slot, revision) => match &mut link {
                Some(active) => active.load_profile(slot, revision, &events).await,
                None => Err("Not connected".into()),
            },
            Work::DuplicateProfile {
                slot,
                revision,
                name,
            } => match &mut link {
                Some(active) => {
                    async {
                        let (_, mut profile) =
                            active.read_saved_profile(slot, revision, &events).await?;
                        profile.name = name;
                        active.save_profile(0, 0, profile, &events).await
                    }
                    .await
                }
                None => Err("Not connected".into()),
            },
            Work::SaveProfile {
                slot,
                revision,
                profile,
            } => match &mut link {
                Some(active) => active.save_profile(slot, revision, profile, &events).await,
                None => Err("Not connected".into()),
            },
            Work::Configure {
                ratio,
                direction,
                minimum,
                maximum,
                dynamics,
            } => {
                if let Some(active) = &mut link {
                    let settings = [
                        ratio,
                        f32::from(direction),
                        minimum,
                        maximum,
                        dynamics[0],
                        dynamics[1],
                        dynamics[2],
                        dynamics[3],
                    ];
                    if let Err(error) = protocol::validate_settings(&settings) {
                        let _ = events.try_send(Event::Error(error));
                        let _ = events.try_send(Event::Done);
                        continue;
                    }
                    let mut mechanics = protocol::floats(&[ratio]);
                    mechanics.push(direction as u8);
                    async {
                        active.send(3, &mechanics, &events).await?;
                        active
                            .send(2, &protocol::floats(&[minimum, maximum]), &events)
                            .await?;
                        active
                            .send(4, &protocol::floats(&dynamics), &events)
                            .await?;
                        let _ = events.try_send(Event::Settings([
                            ratio,
                            f32::from(direction),
                            minimum,
                            maximum,
                            dynamics[0],
                            dynamics[1],
                            dynamics[2],
                            dynamics[3],
                        ]));
                        Ok(())
                    }
                    .await
                } else {
                    Err("Not connected".into())
                }
            }
        };
        if let Err(error) = result {
            let _ = events.try_send(Event::Error(error));
        }
        if foreground {
            let _ = events.try_send(Event::Done);
        }
    }
}

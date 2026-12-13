mod cli;
mod gyro;
mod mdr;
mod pointer;
mod tap;
use clap::Parser;
use cli::{Cli, Mode};
use objc2::rc::{Retained, autoreleasepool};
use objc2_io_bluetooth::{
    IOBluetoothDevice as Device, IOBluetoothSDPDataElement as Element,
    IOBluetoothSDPServiceRecord as Record,
};
use std::{
    fmt::Write,
    process::{Command, ExitCode},
};

fn headset() -> Result<Retained<Device>, String> {
    // IOBluetooth returns an untyped NSArray. Downcast before any device calls.
    let paired = unsafe { Device::pairedDevices() }.ok_or("Нет доступа к Bluetooth.")?;
    let mut devices = paired
        .to_vec()
        .into_iter()
        .filter_map(|obj| obj.downcast::<Device>().ok())
        .filter(|device| unsafe {
            device.isConnected() && device.name().to_string().eq_ignore_ascii_case("ULT WEAR")
        });
    let device = devices.next().ok_or(
        "Подключённые ULT WEAR не найдены. Проверьте Bluetooth и доступ приложения к нему.",
    )?;
    if devices.next().is_some() {
        return Err("Подключено несколько ULT WEAR. Оставьте одну пару.".into());
    }
    Ok(device)
}

fn address(device: &Device) -> Result<String, String> {
    unsafe { device.addressString() }
        .map(|s| s.to_string().replace('-', ":"))
        .ok_or_else(|| "Недоступен адрес ULT WEAR.".into())
}

fn matches_headset(row: &str) -> bool {
    let mut cols = row.split_whitespace();
    matches!(
        (cols.next(), cols.next()),
        (Some("0x54c" | "0x054c"), Some("0xf1e" | "0x0f1e"))
    ) || row.contains("ULT WEAR")
}

fn hid() {
    let output = Command::new("/usr/bin/hidutil").arg("list").output();
    match output {
        Ok(out) if out.status.success() && out.stderr.is_empty() && !out.stdout.is_empty() => {
            let count = String::from_utf8_lossy(&out.stdout)
                .lines()
                .filter(|row| matches_headset(row))
                .count();
            println!("HID (054c:0f1e или ULT WEAR), совпадений: {count}");
        }
        _ => eprintln!("Не удалось проверить HID через hidutil."),
    }
}

fn descriptor(record: &Record) -> Option<Vec<u8>> {
    // SDP HIDDescriptorList: [[0x22, binary text string]]. macOS exposes it as Latin-1.
    let list = unsafe { record.getAttributeDataElement(0x0206)?.getArrayValue()? };
    for entry in list.to_vec() {
        let fields = unsafe { entry.downcast::<Element>().ok()?.getArrayValue()?.to_vec() };
        let [kind, data] = fields.as_slice() else {
            continue;
        };
        let code = unsafe { kind.downcast_ref::<Element>()?.getNumberValue()? };
        if code.unsignedIntValue() != 0x22 {
            continue;
        }
        let text = unsafe { data.downcast_ref::<Element>()?.getStringValue()? };
        return text
            .to_string()
            .chars()
            .map(|ch| u8::try_from(ch).ok())
            .collect();
    }
    None
}

fn tracker(bytes: &[u8]) -> bool {
    bytes.starts_with(&[5, 0x20, 9, 0xe1])
        && [0x44, 0x45, 0x46]
            .iter()
            .all(|&id| bytes.windows(3).any(|w| w == [0x0a, id, 5]))
}

fn mdr_channel(id: &str, port: Option<u8>) -> Option<u8> {
    port.filter(|ch| id == "956c7b26d49a4ba8b03fb17d393cb6e2" && (1..=30).contains(ch))
}

// Read one cached SDP record. Return only a valid Sony MDR port.
fn inspect_service(record: &Record) -> Option<u8> {
    let uuid = unsafe { record.getAttributeDataElement(1)?.getUUIDValue()? };
    let mut id = String::new();
    for byte in uuid.to_vec() {
        write!(id, "{byte:02x}").ok()?;
    }
    let mut channel = 0;
    let port = (unsafe { record.getRFCOMMChannelID(&raw mut channel) } == 0).then_some(channel);
    let name = unsafe { record.getServiceName() }
        .map(|s| s.to_string())
        .unwrap_or_default();
    let suffix = port.map(|ch| format!(" RFCOMM {ch}")).unwrap_or_default();
    println!("  {id} {name}{suffix}");
    if matches!(id.as_str(), "00001124" | "1124") {
        if let Some(bytes) = descriptor(record) {
            println!(
                "    HID Report Descriptor ({} байт): {bytes:02x?}",
                bytes.len()
            );
            if tracker(&bytes) {
                println!("    Признаки трекера головы (Sensors 0x20, поля 0544–0546).");
            }
        } else {
            println!("    Дескриптор HID недоступен.");
        }
    }
    mdr_channel(&id, port)
}

fn services(device: &Device) -> Result<Option<u8>, String> {
    let records = unsafe { device.services() }.ok_or("В кэше macOS нет записей SDP.")?;
    println!("Bluetooth Classic, записей SDP: {}", records.len());
    let mut channel = None;
    // Print every service, even after finding the Sony channel.
    for obj in records.to_vec() {
        if let Ok(record) = obj.downcast::<Record>() {
            channel = inspect_service(&record).or(channel);
        }
    }
    Ok(channel)
}

fn diagnose(device: &Device, seconds: Option<u64>) -> Result<(), String> {
    println!("ULT WEAR подключены.");
    hid();
    let channel = services(device)?;
    let Some(seconds) = seconds else {
        return Ok(());
    };
    let channel = channel.ok_or("Служба Sony MDR v2 не найдена в SDP.")?;
    mdr::listen(device, channel, seconds)
}

fn run(mode: Option<Mode>) -> Result<(), String> {
    let mut report = match &mode {
        Some(Mode::Pointer { report, live, .. }) if *live || report.is_some() => {
            pointer::Report::create(report.as_deref(), *live)?
        }
        _ => return dispatch(mode, None),
    };
    let result = dispatch(mode, Some(&mut report));
    // Finalize even on a failed connection, after the HID cleanup path.
    if let Err(err) = report.finish(result.as_ref().err().map(String::as_str)) {
        return Err(match result {
            Err(cause) => format!("{cause}\n{err}"),
            Ok(()) => err,
        });
    }
    result
}

fn dispatch(mode: Option<Mode>, report: Option<&mut pointer::Report>) -> Result<(), String> {
    let device = headset()?;
    match mode {
        Some(Mode::TapTest { seconds }) => tap::test(address(&device)?, seconds),
        Some(Mode::Pointer {
            seconds,
            angles,
            tap,
            ..
        }) => {
            let range = angles.try_into().unwrap_or([18., 12.]);
            let taps = tap
                .then(|| tap::Taps::open(address(&device)?, true))
                .transpose()?;
            gyro::run(seconds, Some(pointer::Pointer::new(range, taps, report)?))
        }
        Some(Mode::Gyro { seconds }) => {
            println!("ULT WEAR подключены.");
            gyro::run(seconds, None)
        }
        Some(Mode::Listen { seconds }) => diagnose(&device, Some(seconds)),
        None => diagnose(&device, None),
    }
}

fn main() -> ExitCode {
    let cli = match Cli::try_parse() {
        Ok(cli) => cli,
        Err(err) => {
            let _ = err.print();
            return if err.use_stderr() {
                ExitCode::FAILURE
            } else {
                ExitCode::SUCCESS
            };
        }
    };
    match autoreleasepool(|_| run(cli.mode)) {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("{err}");
            ExitCode::FAILURE
        }
    }
}

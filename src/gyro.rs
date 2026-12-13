use crate::pointer::Pointer;
use objc2_core_foundation::{CFDictionary, CFNumber, CFRunLoop, CFString, kCFRunLoopDefaultMode};
use objc2_io_kit::{IOHIDDevice, IOHIDManager, IOHIDReportType};
use std::{
    ffi::c_void,
    io::Write,
    ptr::NonNull,
    sync::atomic::{AtomicBool, Ordering},
    time::{Duration, Instant},
};

fn feature(device: &IOHIDDevice, id: u8) -> Result<Vec<u8>, String> {
    let mut bytes = vec![0u8; 64];
    bytes[0] = id;
    let mut len = bytes.len() as isize;
    // Both pointers remain valid throughout the synchronous IOHID call.
    let rc = unsafe {
        device.report(
            IOHIDReportType::Feature,
            id.into(),
            NonNull::from(&mut bytes[0]),
            NonNull::from(&mut len),
        )
    };
    if rc != 0 || !(1..=64).contains(&len) {
        return Err(format!(
            "Не удалось прочитать HID Feature {id} ({rc:#x}, длина {len})."
        ));
    }
    bytes.truncate(len as usize);
    Ok(bytes)
}

pub fn run(seconds: u64, pointer: Option<Pointer>) -> Result<(), String> {
    let manager = IOHIDManager::new(None, 0);
    // Match only the Sony ULT WEAR custom sensor, never keyboards or trackpads.
    let keys = ["VendorID", "ProductID", "DeviceUsagePage", "DeviceUsage"].map(CFString::from_str);
    let values = [0x054c, 0x0f1e, 0x20, 0xe1].map(CFNumber::new_i32);
    let dict = CFDictionary::from_slices(
        &keys.each_ref().map(|n| &**n),
        &values.each_ref().map(|n| &**n),
    );
    unsafe {
        manager.set_device_matching(Some(dict.as_opaque()));
    }
    let devices = manager.devices().ok_or("macOS не опубликовала HID трекера ULT WEAR. Переподключите наушники по Bluetooth и повторите.")?;
    if devices.count() != 1 {
        return Err(format!(
            "Ожидался один трекер ULT WEAR, найдено {}.",
            devices.count()
        ));
    }
    let mut raw = std::ptr::null();
    // IOHIDManagerCopyDevices returns a retained set of IOHIDDeviceRef.
    // The set with exactly one element is kept alive across the session.
    unsafe {
        devices.values(&mut raw);
    }
    let device = unsafe { raw.cast::<IOHIDDevice>().as_ref() }.ok_or("Пустой указатель HID")?;
    let rc = device.open(0);
    if rc != 0 {
        return Err(format!(
            "macOS не открыла трекер ULT WEAR ({rc:#x}). Проверьте разрешение на мониторинг ввода."
        ));
    }
    let result = inspect(device, seconds, pointer);
    device.close(0);
    result
}

pub fn install_stop() {
    // Let Ctrl+C and SIGTERM go through normal cleanup instead of killing the process.
    unsafe {
        libc::signal(libc::SIGINT, interrupt as *const () as libc::sighandler_t);
        libc::signal(libc::SIGTERM, interrupt as *const () as libc::sighandler_t);
    }
}
pub fn stopped() -> bool {
    STOP.load(Ordering::Relaxed)
}

static STOP: AtomicBool = AtomicBool::new(false);
extern "C" fn interrupt(_: libc::c_int) {
    STOP.store(true, Ordering::Relaxed);
}

// ULT WEAR firmware 2.1.0: Feature 1 = ID, then [interval:6, power:1, report:1].
// Logical 5 maps to ~17 ms in the device's 0..63 / 10..100 ms descriptor.
const ACTIVE: u8 = (5 << 2) | 3;
fn set_state(device: &IOHIDDevice, value: u8) -> Result<(), String> {
    let mut report = [1, value];
    let rc = unsafe {
        device.set_report(
            IOHIDReportType::Feature,
            1,
            NonNull::from(&mut report[0]),
            2,
        )
    };
    if rc != 0 {
        return Err(format!("HID SetReport 1: {rc:#x}"));
    }
    if feature(device, 1)? != report {
        return Err(format!("Трекер не подтвердил режим {value:#04x}."));
    }
    Ok(())
}

#[derive(Clone, Copy, Default)]
struct Samples {
    count: usize,
    changes: usize,
    last: Option<[i16; 6]>,
    max: [f64; 3],
    invalid: usize,
    epoch: u8,
    resets: usize,
}

// Physical limits in the 170-byte HID descriptor: ±π rad, ±32 rad/s.
fn decode(data: &[u8]) -> Option<([i16; 6], u8)> {
    let input = match data {
        [1, rest @ ..] if rest.len() == 13 => rest,
        bytes if bytes.len() == 13 => bytes,
        _ => return None,
    };
    Some((
        std::array::from_fn(|i| i16::from_le_bytes([input[2 * i], input[2 * i + 1]])),
        input[12],
    ))
}
fn speeds(v: [i16; 6]) -> [f64; 3] {
    std::array::from_fn(|i| (f64::from(v[i + 3]) * 32.0 / 32767.0).to_degrees())
}

impl Samples {
    fn record(self, report: Option<([i16; 6], u8)>) -> Self {
        let Some((raw, epoch)) = report else {
            return Self {
                invalid: self.invalid + 1,
                ..self
            };
        };
        let rates = speeds(raw);
        Self {
            count: self.count + 1,
            changes: self.changes + usize::from(self.last.is_some_and(|prev| prev != raw)),
            resets: self.resets + usize::from(self.last.is_some() && self.epoch != epoch),
            last: Some(raw),
            epoch,
            max: std::array::from_fn(|i| self.max[i].max(rates[i].abs())),
            ..self
        }
    }

    fn validate(self) -> Result<(), String> {
        match (self.count, self.changes) {
            (0, _) => Err("Нет отчётов движения. Проверьте вывод стереозвука на ULT WEAR.".into()),
            (_, 0) => Err("Показания не менялись на протяжении замера.".into()),
            _ => Ok(()),
        }
    }
}

#[derive(Clone, Copy, Default)]
struct Timing {
    changes: usize,
    last_change: Duration,
    printed: usize,
    next_print: Duration,
}

struct Actions {
    start_silence: bool,
    print: Option<[i16; 6]>,
}

impl Timing {
    fn tick(
        self,
        now: Duration,
        samples: Samples,
        pointing: bool,
        playing: bool,
    ) -> Result<(Self, Actions), &'static str> {
        let last_change = if samples.changes == self.changes {
            self.last_change
        } else {
            now
        };
        let idle = now - last_change;
        if pointing && idle > Duration::from_secs(5) {
            return Err("Нет свежих данных трекера 5 секунд. Управление остановлено.");
        }
        let delay = if pointing {
            Duration::from_millis(180)
        } else {
            Duration::from_secs(1)
        };
        let print = samples
            .last
            .filter(|_| !pointing && now >= self.next_print && samples.count > self.printed);
        let next = Self {
            changes: samples.changes,
            last_change,
            printed: print.map_or(self.printed, |_| samples.count),
            next_print: print.map_or(self.next_print, |_| now + Duration::from_millis(200)),
        };
        Ok((
            next,
            Actions {
                start_silence: !playing && idle >= delay,
                print,
            },
        ))
    }
}

unsafe extern "C-unwind" fn input(
    ctx: *mut c_void,
    status: i32,
    _sender: *mut c_void,
    kind: IOHIDReportType,
    id: u32,
    data: NonNull<u8>,
    len: isize,
) {
    // Only the main CFRunLoop dispatches this callback, while Samples is live.
    let s = unsafe { &mut *ctx.cast::<Samples>() };
    let report =
        if status == 0 && kind == IOHIDReportType::Input && id == 1 && (13..=14).contains(&len) {
            decode(unsafe { std::slice::from_raw_parts(data.as_ptr(), len as usize) })
        } else {
            None
        };
    *s = s.record(report);
}

fn inspect(device: &IOHIDDevice, seconds: u64, mut pointer: Option<Pointer>) -> Result<(), String> {
    let info = feature(device, 2)?;
    if info.len() != 40 || !info.starts_with(b"\x02#AndroidHeadTracker#1.0") {
        return Err("Неизвестный формат трекера. Режим не менялся.".into());
    }
    let state = feature(device, 1)?;
    let &[1, original] = state.as_slice() else {
        return Err("Неизвестный формат режима HID.".into());
    };
    println!("Android Head Tracker 1.0 · исходный режим {original:#04x}.");
    install_stop();
    let mut samples = Samples::default();
    let mut buf = [0u8; 64];
    let loop_ref = CFRunLoop::current().ok_or("Нет CFRunLoop.")?;
    let mode = unsafe { kCFRunLoopDefaultMode }.ok_or("Нет стандартного режима CFRunLoop.")?;
    // The buffer and context outlive the subscription. No dispatch queue is used.
    unsafe {
        device.register_input_report_callback(
            NonNull::from(&mut buf[0]),
            64,
            Some(input),
            std::ptr::addr_of_mut!(samples).cast(),
        );
        device.schedule_with_run_loop(&loop_ref, mode);
    }
    let change = original & 3 != 3;
    let result = (|| {
        if change {
            set_state(device, ACTIVE)?;
        }
        if let Some(p) = &pointer {
            p.start();
        } else {
            let _ = writeln!(
                std::io::stdout(),
                "СТАРТ · {seconds} с · угловая скорость в °/с, вектор поворота в градусах."
            );
        }
        let limit = if seconds == 0 {
            Duration::MAX
        } else {
            Duration::from_secs(seconds)
        };
        let start = Instant::now();
        let mut timing = Timing::default();
        let mut silence: Option<Silence> = None;
        let mut hotkey_stop = false;
        while start.elapsed() < limit && !STOP.load(Ordering::Relaxed) {
            CFRunLoop::run_in_mode(
                Some(mode),
                if pointer.is_some() { 0.008 } else { 0.025 },
                false,
            );
            let elapsed = start.elapsed();
            if elapsed >= limit || STOP.load(Ordering::Relaxed) {
                break;
            }
            if let Some(player) = silence.as_mut().and_then(|s| s.player.as_mut())
                && let Ok(Some(status)) = player.try_wait()
            {
                if !status.success() {
                    return Err(format!("Ошибка воспроизведения тишины: {status}"));
                }
                silence = None;
            }
            let (next, actions) =
                timing.tick(elapsed, samples, pointer.is_some(), silence.is_some())?;
            timing = next;
            if actions.start_silence {
                let _ = writeln!(
                    std::io::stdout(),
                    "Нет новых показаний. Поддерживаю аудиопоток цифровой тишиной."
                );
                silence = Some(
                    Silence::start((limit.as_secs() - elapsed.as_secs()).min(1800))
                        .map_err(|err| format!("Ошибка запуска тишины: {err}"))?,
                );
            }
            if let Some(p) = &mut pointer
                && !p.update(elapsed, samples.count, samples.resets, samples.last)?
            {
                hotkey_stop = true;
                break;
            }
            if let Some(v) = actions.print {
                let angles: [f64; 3] = std::array::from_fn(|i| f64::from(v[i]) * 180. / 32767.);
                let _ = writeln!(
                    std::io::stdout(),
                    "{:6.2} с  ω XYZ {:7.2?}  r XYZ {:7.2?}  #{}",
                    elapsed.as_secs_f64(),
                    speeds(v),
                    angles,
                    samples.count
                );
            }
        }
        let rate = samples.count as f64 / start.elapsed().as_secs_f64();
        let _ = writeln!(
            std::io::stdout(),
            "Отчётов {} ({rate:.1} Гц), изменений {}, сбросов {}, ошибок {}. Пики |ω| XYZ {:.2?} °/с.",
            samples.count,
            samples.changes,
            samples.resets,
            samples.invalid,
            samples.max
        );
        let stopped = hotkey_stop || STOP.load(Ordering::Relaxed);
        if let Some(p) = pointer {
            p.finish(stopped)?;
        }
        if stopped { Ok(()) } else { samples.validate() }
    })();
    unsafe {
        device.unschedule_from_run_loop(&loop_ref, mode);
        device.register_input_report_callback(
            NonNull::from(&mut buf[0]),
            64,
            None,
            std::ptr::null_mut(),
        );
    }
    if change {
        set_state(device, original)
            .map_err(|e| format!("Не удалось подтвердить восстановление {original:#04x}: {e}"))?;
        println!("Исходный режим {original:#04x} восстановлен и проверен.");
    }
    result
}

// Some ULT WEAR sessions only publish motion while the stereo link is active.
// A sparse PCM file contains only zeros. No microphone or volume controls are used.
struct Silence {
    path: std::path::PathBuf,
    player: Option<std::process::Child>,
}
impl Silence {
    fn start(seconds: u64) -> std::io::Result<Self> {
        let path = std::env::temp_dir().join(format!("ult-probe-{}.wav", std::process::id()));
        let mut file = std::fs::File::create_new(&path)?;
        let mut guard = Self { path, player: None };
        let size = 44100 * 4 * (seconds as u32 + 1);
        file.write_all(b"RIFF")?;
        file.write_all(&(36 + size).to_le_bytes())?;
        file.write_all(b"WAVEfmt \x10\0\0\0\x01\0\x02\0")?;
        file.write_all(&44100u32.to_le_bytes())?;
        file.write_all(&176400u32.to_le_bytes())?;
        file.write_all(b"\x04\0\x10\0data")?;
        file.write_all(&size.to_le_bytes())?;
        file.set_len(44 + u64::from(size))?;
        drop(file);
        guard.player = Some(
            std::process::Command::new("/usr/bin/afplay")
                .arg(&guard.path)
                .spawn()?,
        );
        Ok(guard)
    }
}
impl Drop for Silence {
    fn drop(&mut self) {
        if let Some(player) = self.player.as_mut() {
            let _ = player.kill();
            let _ = player.wait();
        }
        let _ = std::fs::remove_file(&self.path);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn report_layout_and_scale() {
        let bytes = [1, 0xff, 0x7f, 0x01, 0x80, 0, 0, 0, 4, 0, 0xfc, 0, 0, 17];
        let (raw, epoch) = decode(&bytes).unwrap();
        assert_eq!(decode(&bytes[1..]), Some((raw, epoch)));
        assert_eq!(raw, [32767, -32767, 0, 1024, -1024, 0]);
        assert_eq!(epoch, 17);
        let [x, y, z] = speeds(raw);
        assert!((x - 57.2975).abs() < 0.001 && x == -y && z == 0.0);
        assert!(decode(&[2; 14]).is_none());
        assert!(decode(&[1; 12]).is_none());
    }

    #[test]
    fn report_statistics_and_idle_actions() {
        let ms = Duration::from_millis;
        let first = Samples::default().record(Some(([0; 6], 1)));
        let sample = first
            .record(None)
            .record(Some(([0; 6], 1)))
            .record(Some(([1024; 6], 2)));
        assert_eq!(
            (sample.count, sample.changes, sample.resets, sample.invalid),
            (3, 1, 1, 1)
        );
        assert_eq!(sample.max, speeds([1024; 6]));
        assert!(first.validate().is_err());
        assert!(sample.validate().is_ok());
        let tick = |t, playing| Timing::default().tick(ms(t), first, true, playing);
        assert!(!tick(179, false).unwrap().1.start_silence);
        assert!(tick(180, false).unwrap().1.start_silence);
        assert!(!tick(180, true).unwrap().1.start_silence);
        assert!(tick(5001, true).is_err());
        let (timing, actions) = Timing::default()
            .tick(ms(5500), sample, false, false)
            .unwrap();
        assert_eq!(actions.print, sample.last);
        assert!(!actions.start_silence);
        assert!(
            timing
                .tick(ms(6500), sample, false, false)
                .unwrap()
                .1
                .start_silence
        );
        assert!(
            timing
                .tick(ms(6500), sample, false, false)
                .unwrap()
                .1
                .print
                .is_none()
        );
    }
}

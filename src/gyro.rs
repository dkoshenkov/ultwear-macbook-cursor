use crate::pointer::Pointer;
use objc2_core_foundation::{
    CFDictionary, CFNumber, CFRetained, CFRunLoop, CFSet, CFString, kCFRunLoopDefaultMode,
};
use objc2_io_kit::{IOHIDDevice, IOHIDManager, IOHIDReportType};
use std::{
    cell::Cell,
    ffi::c_void,
    io::Write,
    ptr::NonNull,
    sync::atomic::{AtomicBool, Ordering},
    time::{Duration, Instant},
};

fn feature(device: &IOHIDDevice, id: u8) -> Result<Vec<u8>, String> {
    let mut bytes = vec![0u8; 64];
    bytes[0] = id;
    let mut len = bytes.len().cast_signed();
    // Both pointers remain valid throughout the synchronous IOHID call.
    let rc = unsafe {
        device.report(
            IOHIDReportType::Feature,
            id.into(),
            NonNull::from(bytes.as_mut_slice()).cast(),
            NonNull::from(&mut len),
        )
    };
    if rc != 0 || !(1..=bytes.len().cast_signed()).contains(&len) {
        return Err(format!(
            "Не удалось прочитать HID Feature {id} ({rc:#x}, длина {len})."
        ));
    }
    bytes.truncate(len.cast_unsigned());
    Ok(bytes)
}

fn tracker_manager() -> CFRetained<IOHIDManager> {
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
    manager
}

pub fn run(seconds: u64, pointer: Option<Pointer<'_>>) -> Result<(), String> {
    const WAIT: Duration = Duration::from_secs(8);
    const POLL: Duration = Duration::from_millis(200);
    install_stop();
    let start = Instant::now();
    let mut waiting = false;
    while !stopped() {
        // A fresh snapshot can see a tracker published after the audio connection.
        let manager = tracker_manager();
        let devices = manager.devices();
        if stopped() || (pointer.is_some() && Pointer::stop_requested()) {
            return Ok(());
        }
        if let Some(devices) = devices.filter(|set| set.count() > 0) {
            return run_tracker(&devices, seconds, pointer);
        }
        let remaining = WAIT.saturating_sub(start.elapsed());
        if remaining.is_zero() {
            return Err("За 8 с macOS не обнаружила HID трекера ULT WEAR. Переподключите наушники по Bluetooth и повторите.".into());
        }
        if !waiting {
            eprintln!("Жду появления HID трекера ULT WEAR до 8 с. Для отмены нажмите Ctrl+C.");
            waiting = true;
        }
        std::thread::sleep(POLL.min(remaining));
    }
    Ok(())
}

fn run_tracker(devices: &CFSet, seconds: u64, pointer: Option<Pointer<'_>>) -> Result<(), String> {
    if devices.count() != 1 {
        return Err(format!(
            "Ожидался один трекер ULT WEAR, найдено {}.",
            devices.count()
        ));
    }
    let mut device_ptr = std::ptr::null();
    // IOHIDManagerCopyDevices returns a retained set of IOHIDDeviceRef.
    // The set with exactly one element is kept alive across the session.
    unsafe {
        devices.values(&raw mut device_ptr);
    }
    let device =
        unsafe { device_ptr.cast::<IOHIDDevice>().as_ref() }.ok_or("Пустой указатель HID")?;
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
            NonNull::from(&mut report).cast(),
            report.len().cast_signed(),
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

    // Identical startup reports must not calibrate the cursor or arm clicks.
    fn motion(self) -> Option<[i16; 6]> {
        self.last.filter(|_| self.changes > 0)
    }

    fn validate(self) -> Result<(), &'static str> {
        match (self.count, self.changes) {
            (0, _) if self.invalid > 0 => {
                Err("HID открыт, но формат отчётов движения не распознан.")
            }
            (0, _) => Err(
                "HID открыт, но отчёты не поступают. Наденьте ULT WEAR, выберите их для стереовывода и проверьте данные через --gyro 10.",
            ),
            (_, 0) => Err(
                "Отчёты HID приходят, но показания не меняются. Проверьте посадку наушников и стереовывод на ULT WEAR.",
            ),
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
    // Restore this inactive mode briefly before a single retry during startup.
    retry_from: Option<u8>,
}

struct Actions {
    start_silence: bool,
    retry_from: Option<u8>,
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
        let idle = now.saturating_sub(last_change);
        if pointing && idle > Duration::from_secs(5) {
            samples.validate()?;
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
        // The first changing report permanently cancels the startup retry.
        let mut pending = self.retry_from.filter(|_| samples.changes == 0);
        let retry_from = if playing && now >= Duration::from_secs(2) {
            pending.take()
        } else {
            None
        };
        let next = Self {
            retry_from: pending,
            changes: samples.changes,
            last_change,
            printed: print.map_or(self.printed, |_| samples.count),
            next_print: print.map_or(self.next_print, |_| now + Duration::from_millis(200)),
        };
        Ok((
            next,
            Actions {
                start_silence: !playing && idle >= delay,
                retry_from,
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
    // The main run loop is the only reader and writer of this cell.
    let reports = unsafe { &*ctx.cast::<Cell<Samples>>() };
    let report =
        if status == 0 && kind == IOHIDReportType::Input && id == 1 && (13..=14).contains(&len) {
            decode(unsafe { std::slice::from_raw_parts(data.as_ptr(), len.cast_unsigned()) })
        } else {
            None
        };
    reports.update(|samples| samples.record(report));
}

fn inspect(device: &IOHIDDevice, seconds: u64, pointer: Option<Pointer<'_>>) -> Result<(), String> {
    let info = feature(device, 2)?;
    if info.len() != 40 || !info.starts_with(b"\x02#AndroidHeadTracker#1.0") {
        return Err("Неизвестный формат трекера. Режим не менялся.".into());
    }
    let state = feature(device, 1)?;
    let &[1, original] = state.as_slice() else {
        return Err("Неизвестный формат режима HID.".into());
    };
    println!("Android Head Tracker 1.0 · исходный режим {original:#04x}.");
    let reports = Cell::new(Samples::default());
    let mut buf = [0u8; 64];
    let capacity = buf.len().cast_signed();
    let buffer = NonNull::from(&mut buf).cast();
    let loop_ref = CFRunLoop::current().ok_or("Нет CFRunLoop.")?;
    let mode = unsafe { kCFRunLoopDefaultMode }.ok_or("Нет стандартного режима CFRunLoop.")?;
    // The buffer and context outlive the subscription. No dispatch queue is used.
    unsafe {
        device.register_input_report_callback(
            buffer,
            capacity,
            Some(input),
            std::ptr::from_ref(&reports).cast_mut().cast(),
        );
        device.schedule_with_run_loop(&loop_ref, mode);
    }
    let restore = (original & 3 != 3).then_some(original);
    // Keep cleanup on the common path, including a failed activation or session.
    let activation = if restore.is_some() {
        set_state(device, ACTIVE)
    } else {
        Ok(())
    };
    let result =
        activation.and_then(|()| run_session(device, restore, mode, &reports, seconds, pointer));
    unsafe {
        device.unschedule_from_run_loop(&loop_ref, mode);
        device.register_input_report_callback(buffer, capacity, None, std::ptr::null_mut());
    }
    if let Some(original) = restore {
        set_state(device, original)
            .map_err(|e| format!("Не удалось подтвердить восстановление {original:#04x}: {e}"))?;
        println!("Исходный режим {original:#04x} восстановлен и проверен.");
    }
    result
}

fn run_session(
    device: &IOHIDDevice,
    retry_from: Option<u8>,
    mode: &CFString,
    reports: &Cell<Samples>,
    seconds: u64,
    mut pointer: Option<Pointer<'_>>,
) -> Result<(), String> {
    if let Some(p) = &mut pointer {
        p.start(seconds);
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
    let pointing = pointer.is_some();
    let poll_interval = if pointing { 0.008 } else { 0.025 };
    let start = Instant::now();
    let mut timing = Timing {
        retry_from,
        ..Timing::default()
    };
    let mut silence: Option<Silence> = None;
    let mut hotkey_stop = false;

    while start.elapsed() < limit && !stopped() {
        CFRunLoop::run_in_mode(Some(mode), poll_interval, false);
        let elapsed = start.elapsed();
        if elapsed >= limit || stopped() {
            break;
        }
        if let Some(player) = &mut silence
            && player.finished()?
        {
            silence = None;
        }

        let samples = reports.get();
        let (next, actions) = timing.tick(elapsed, samples, pointing, silence.is_some())?;
        timing = next;
        if actions.start_silence {
            let _ = writeln!(
                std::io::stdout(),
                "Нет новых показаний. Поддерживаю аудиопоток цифровой тишиной."
            );
            let remaining = limit.as_secs() - elapsed.as_secs();
            silence = Some(
                Silence::start(remaining).map_err(|err| format!("Ошибка запуска тишины: {err}"))?,
            );
        }
        if let Some(original) = actions.retry_from {
            let _ = writeln!(
                std::io::stdout(),
                "Нет изменений показаний. Повторно включаю трекер во время воспроизведения тишины."
            );
            set_state(device, original)?;
            if stopped() {
                break;
            }
            set_state(device, ACTIVE)?;
            continue;
        }
        if let Some(p) = &mut pointer
            && !p.update(elapsed, samples.count, samples.resets, samples.motion())?
        {
            hotkey_stop = true;
            break;
        }
        if let Some(raw) = actions.print {
            print_sample(elapsed, samples.count, raw);
        }
    }

    let samples = reports.get();
    let elapsed = start.elapsed();
    print_summary(elapsed, samples);
    let interrupted = hotkey_stop || stopped();
    if !interrupted {
        samples.validate()?;
    }
    if let Some(mut p) = pointer {
        let reason = if hotkey_stop {
            "Нажаты Control+Option.".to_owned()
        } else if interrupted {
            "Получен сигнал остановки (Ctrl+C или SIGTERM).".to_owned()
        } else {
            format!("Истёк таймер {seconds} с.")
        };
        p.finish(interrupted, elapsed, &reason)?;
    }
    Ok(())
}

fn print_summary(elapsed: Duration, samples: Samples) {
    let rate = samples.count as f64 / elapsed.as_secs_f64();
    let _ = writeln!(
        std::io::stdout(),
        "Отчётов {} ({rate:.1} Гц), изменений {}, сбросов {}, ошибок {}. Пики |ω| XYZ {:.2?} °/с.",
        samples.count,
        samples.changes,
        samples.resets,
        samples.invalid,
        samples.max
    );
}

fn print_sample(elapsed: Duration, count: usize, raw: [i16; 6]) {
    let angles: [f64; 3] = std::array::from_fn(|i| f64::from(raw[i]) * 180. / 32767.);
    let _ = writeln!(
        std::io::stdout(),
        "{:6.2} с  ω XYZ {:7.2?}  r XYZ {angles:7.2?}  #{count}",
        elapsed.as_secs_f64(),
        speeds(raw)
    );
}

// Some ULT WEAR sessions only publish motion while the stereo link is active.
// A sparse PCM file contains only zeros. No microphone or volume controls are used.
struct Silence {
    path: std::path::PathBuf,
    player: Option<std::process::Child>,
}
impl Silence {
    fn start(seconds: u64) -> std::io::Result<Self> {
        const SAMPLE_RATE: u32 = 44_100;
        const BYTE_RATE: u32 = SAMPLE_RATE * 4; // two 16-bit channels

        let path = std::env::temp_dir().join(format!("ult-probe-{}.wav", std::process::id()));
        let mut file = std::fs::File::create_new(&path)?;
        let mut guard = Self { path, player: None };
        let seconds = u32::try_from(seconds).unwrap_or(u32::MAX).min(1800);
        let size = BYTE_RATE * (seconds + 1);
        file.write_all(b"RIFF")?;
        file.write_all(&(36 + size).to_le_bytes())?;
        file.write_all(b"WAVEfmt \x10\0\0\0\x01\0\x02\0")?;
        file.write_all(&SAMPLE_RATE.to_le_bytes())?;
        file.write_all(&BYTE_RATE.to_le_bytes())?;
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

    fn finished(&mut self) -> Result<bool, String> {
        let Some(player) = &mut self.player else {
            return Ok(true);
        };
        match player.try_wait() {
            Ok(None) => Ok(false),
            Ok(Some(status)) if status.success() => Ok(true),
            Ok(Some(status)) => Err(format!("Ошибка воспроизведения тишины: {status}")),
            Err(err) => Err(format!(
                "Не удалось проверить воспроизведение тишины: {err}"
            )),
        }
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
#[path = "tests/gyro.rs"]
mod tests;

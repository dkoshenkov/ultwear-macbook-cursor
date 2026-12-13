// AVRCP Play and Pause from this headset only. These are commands, not proof
// of touch: Sony's automatic wear detection can also send a media command.
#![forbid(unsafe_code)]

use chrono::{Local, NaiveDateTime};
use objc2_core_graphics::{CGPreflightPostEventAccess, CGRequestPostEventAccess};
use std::{
    io::{BufRead, BufReader, Write},
    process::{Child, Command, Stdio},
    sync::mpsc::{self, Receiver, TryRecvError},
    thread,
    time::{Duration, Instant, SystemTime},
};

const PREDICATE: &str = r#"process == "bluetoothd" AND category == "Server.Remote" AND (eventMessage BEGINSWITH "Received AVRCP Play command from device " OR eventMessage BEGINSWITH "Received AVRCP Pause command from device ")"#;
const MAX_AGE: Duration = Duration::from_millis(500);
const COOLDOWN: Duration = Duration::from_millis(800);

fn command(line: &str, address: &str) -> Option<&'static str> {
    let (_, msg) = line.split_once(" [com.apple.bluetooth:Server.Remote] Received AVRCP ")?;
    let (cmd, from) = msg.split_once(" command from device ")?;
    if !from.trim().replace('-', ":").eq_ignore_ascii_case(address) {
        return None;
    }
    match cmd {
        "Play" => Some("Play"),
        "Pause" => Some("Pause"),
        _ => None,
    }
}

// Check the originating timestamp as well as time spent in the local queue.
// Discard old messages if the log stream stalls or its output format changes.
fn occurred(line: &str) -> Option<SystemTime> {
    // Compact log timestamps are local. Reject invalid or ambiguous wall times.
    let stamp = line.get(..23)?;
    if stamp.as_bytes()[19] != b'.' {
        return None;
    }
    NaiveDateTime::parse_from_str(stamp, "%Y-%m-%d %H:%M:%S%.3f")
        .ok()?
        .and_local_timezone(Local)
        .single()
        .map(SystemTime::from)
}

pub struct Taps {
    log: Child,
    events: Receiver<(SystemTime, &'static str)>,
    last: Option<Instant>,
}

// Log timestamps use wall time. The cooldown uses the monotonic clock.
fn filter_tap(
    last: Option<Instant>,
    (time, cmd): (SystemTime, &'static str),
    wall: SystemTime,
    now: Instant,
) -> (Option<Instant>, Option<&'static str>) {
    if wall.duration_since(time).is_ok_and(|age| age < MAX_AGE)
        && last.is_none_or(|t| now.duration_since(t) > COOLDOWN)
    {
        (Some(now), Some(cmd))
    } else {
        (last, None)
    }
}

impl Taps {
    pub fn open(address: String, clicks: bool) -> Result<Self, String> {
        if address.len() != 17
            || address.split(':').count() != 6
            || !address
                .split(':')
                .all(|s| s.len() == 2 && u8::from_str_radix(s, 16).is_ok())
        {
            return Err("Не удалось проверить адрес ULT WEAR.".into());
        }
        if clicks && !CGPreflightPostEventAccess() {
            CGRequestPostEventAccess();
            return Err("Для --tap разрешите приложению терминала управлять Mac в разделе «Конфиденциальность и безопасность» → «Управление устройством и доступ к данным» (в других версиях macOS — «Универсальный доступ»), затем запустите заново. Без --tap разрешение для кликов не нужно.".into());
        }
        let mut log = Command::new("/usr/bin/log")
            .args([
                "stream",
                "--style",
                "compact",
                "--color",
                "none",
                "--predicate",
                PREDICATE,
            ])
            .stdout(Stdio::piped())
            .spawn()
            .map_err(|e| format!("Не удалось открыть журнал AVRCP: {e}"))?;
        let output = log.stdout.take().unwrap();
        let (tx, events) = mpsc::sync_channel(1);
        thread::spawn(move || {
            for line in BufReader::new(output).lines().map_while(Result::ok) {
                if let Some(cmd) = command(&line, &address)
                    && let Some(time) = occurred(&line)
                {
                    let _ = tx.try_send((time, cmd));
                }
            }
        });
        Ok(Self {
            log,
            events,
            last: None,
        })
    }

    pub fn poll(&mut self) -> Result<Option<&'static str>, String> {
        match self.events.try_recv() {
            Ok(event) => {
                let (last, cmd) = filter_tap(self.last, event, SystemTime::now(), Instant::now());
                self.last = last;
                Ok(cmd)
            }
            Err(TryRecvError::Empty) => Ok(None),
            Err(TryRecvError::Disconnected) => Err("Поток журнала AVRCP остановился.".into()),
        }
    }
}

impl Drop for Taps {
    fn drop(&mut self) {
        let _ = self.log.kill();
        let _ = self.log.wait();
    }
}

pub fn test(address: String, seconds: u64) -> Result<(), String> {
    let mut taps = Taps::open(address, false)?;
    crate::gyro::install_stop();
    println!(
        "Проверка {seconds} с без движения и кликов. Двойной тап может переключить воспроизведение."
    );
    let begin = Instant::now();
    let mut count = 0;
    while begin.elapsed() < Duration::from_secs(seconds) && !crate::gyro::stopped() {
        if let Some(cmd) = taps.poll()? {
            count += 1;
            let _ = writeln!(
                std::io::stdout(),
                "{:.2} с · Sony AVRCP {cmd} · тестовое событие №{count}",
                begin.elapsed().as_secs_f64()
            );
        }
        thread::sleep(Duration::from_millis(10));
    }
    println!("Принято команд: {count}. Кликов нет.");
    Ok(())
}

#[cfg(test)]
#[path = "tests/tap.rs"]
mod tests;

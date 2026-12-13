// Only the frames consumed by State::step are recorded. No global pointer polling.
use super::live::Live;
use super::{Action, Aim, DEAD_ZONE, Frame, State, direction, offset, screen_point, target};
use objc2_core_foundation::CGRect;
use std::{
    fs::File,
    io::{BufWriter, Write},
    os::unix::fs::OpenOptionsExt,
    path::{Path, PathBuf},
    time::{Duration, Instant},
};

const HEADER: &str = r#"<!doctype html><html lang="ru"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'">
<title>ULT WEAR · Движение курсора</title>
<script>const samples=["#;
const VIEW: &str = include_str!("report.html");

pub struct Report {
    file: Option<(BufWriter<File>, PathBuf)>,
    live: Option<Live>,
    bounds: CGRect,
    range: [f64; 2],
    started: Option<Instant>,
    end: Option<(Duration, String)>,
    last_count: usize,
}

impl Report {
    fn create_file(path: &Path) -> Result<(BufWriter<File>, PathBuf), String> {
        let file = File::options()
            .write(true)
            .create_new(true)
            .mode(0o600)
            .open(path)
            .map_err(|err| {
                if err.kind() == std::io::ErrorKind::AlreadyExists {
                    format!(
                        "Файл {} уже существует. Выберите новое имя для --report.",
                        path.display()
                    )
                } else {
                    format!("Не удалось создать отчёт {}: {err}", path.display())
                }
            })?;
        let mut out = BufWriter::new(file);
        writeln!(out, "{HEADER}").map_err(write_error)?;
        Ok((out, path.into()))
    }

    pub fn create(path: Option<&Path>, live: bool) -> Result<Self, String> {
        let live = live
            .then(Live::bind)
            .transpose()
            .map_err(|e| format!("Не удалось открыть локальный график: {e}"))?;
        let file = path.map(Self::create_file).transpose()?;
        Ok(Self {
            file,
            live,
            bounds: CGRect::default(),
            range: [0.; 2],
            started: None,
            end: None,
            last_count: 0,
        })
    }

    pub(super) fn start(&mut self, bounds: CGRect, range: [f64; 2]) {
        self.bounds = bounds;
        self.range = range;
        if let Some(live) = &self.live {
            let header = HEADER.replace(
                "default-src 'none';",
                "default-src 'none'; connect-src 'self';",
            );
            let meta = self.metadata(Duration::ZERO, true);
            let view = VIEW.replace("{{reason}}", "Подключение к трекеру…");
            live.start(format!("{header}];const meta={meta};</script>{view}"));
        }
        self.started = Some(Instant::now());
    }

    fn metadata(&self, elapsed: Duration, live: bool) -> String {
        let size = self.bounds.size;
        let origin = self.bounds.origin;
        let [rx, ry] = self.range;
        format!(
            "{{duration:{},size:[{},{}],origin:[{},{}],range:[{rx},{ry}],dead:{DEAD_ZONE},live:{live}}}",
            elapsed.as_millis(),
            size.width,
            size.height,
            origin.x,
            origin.y
        )
    }

    pub(super) fn record(
        &mut self,
        frame: Frame,
        next: State,
        action: &Action,
    ) -> Result<(), String> {
        if frame.count == self.last_count && frame.tap.is_none() && matches!(action, Action::Hold) {
            return Ok(());
        }
        self.last_count = frame.count;
        let event = match action {
            Action::Stop => return Ok(()),
            Action::Recenter if next.centering => "center",
            Action::Recenter => "reset",
            Action::Click(_) => "click",
            Action::Move(_) => "move",
            Action::Hold if frame.buttons => "button",
            Action::Hold if frame.now < next.freeze_until => "freeze",
            Action::Hold => match next.aim {
                Aim::Waiting => "wait",
                Aim::Calibrating { .. } => "calibrate",
                Aim::Tracking { .. } => "hold",
            },
        };
        let skipped = frame.tap.is_some() && !matches!(action, Action::Click(_));
        // [ms, report number, action, skipped tap, yaw/right, pitch/down, goal x/y, cursor x/y]
        let mut row = format!(
            "[{},{},\"{event}\",{skipped},",
            frame.now.as_millis(),
            frame.count
        );
        if let (Aim::Tracking { center, .. }, Some(raw)) = (next.aim, frame.raw) {
            let angles = direction(raw);
            let [x, y] = offset(center, angles);
            let goal = screen_point(self.bounds, target(center, angles, self.range));
            row.push_str(&format!("{x:.4},{y:.4},{},{},", goal.x, goal.y));
        } else {
            row.push_str("null,null,null,null,");
        }
        match next.last_point {
            Some(p) => row.push_str(&format!("{},{}]", p.x, p.y)),
            None => row.push_str("null,null]"),
        }
        if let Some((out, _)) = &mut self.file {
            writeln!(out, "{row},").map_err(write_error)?;
        }
        if let Some(live) = &self.live {
            live.record(frame.now.as_millis(), row);
        }
        Ok(())
    }

    pub(super) fn end(&mut self, elapsed: Duration, reason: &str) {
        self.end = Some((elapsed, reason.to_owned()));
    }

    pub fn finish(mut self, error: Option<&str>) -> Result<(), String> {
        let (elapsed, reason) = self.end.take().unwrap_or_else(|| {
            (
                self.started.map_or(Duration::ZERO, |s| s.elapsed()),
                "Остановлено до запуска.".into(),
            )
        });
        let reason = error.unwrap_or(&reason);
        if let Some(live) = self.live.take() {
            live.finish(reason);
        }
        let Some((mut out, path)) = self.file.take() else {
            return Ok(());
        };
        let reason = reason
            .replace('&', "&amp;")
            .replace('<', "&lt;")
            .replace('>', "&gt;");
        let meta = self.metadata(elapsed, false);
        writeln!(out, "];const meta={meta};</script>").map_err(write_error)?;
        let html = VIEW.replace("{{reason}}", &reason);
        out.write_all(html.as_bytes())
            .and_then(|()| out.flush())
            .map_err(write_error)?;
        println!("Отчёт сохранён в {}", path.display());
        Ok(())
    }
}

fn write_error(err: std::io::Error) -> String {
    format!("Не удалось записать HTML-отчёт: {err}")
}

#[cfg(test)]
#[path = "../tests/report.rs"]
mod tests;

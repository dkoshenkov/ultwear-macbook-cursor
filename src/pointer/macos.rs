use super::{Action, Aim, Frame, State, stopping};
use crate::tap::Taps;
use objc2_core_foundation::{CFRetained, CGPoint, CGRect};
use objc2_core_graphics::{
    CGDisplayBounds, CGError, CGEvent, CGEventSource, CGEventSourceStateID, CGEventTapLocation,
    CGEventType, CGMainDisplayID, CGMouseButton, CGWarpMouseCursorPosition,
};
use std::{io::Write, time::Duration};

fn position() -> Result<CGPoint, String> {
    let event = CGEvent::new(None).ok_or("Не удалось получить положение курсора.")?;
    Ok(CGEvent::location(Some(&event)))
}

fn click_events(point: CGPoint) -> Result<[CFRetained<CGEvent>; 2], &'static str> {
    // Allocate both events before posting either. Drop releases both on every path.
    let event = |kind| {
        CGEvent::new_mouse_event(None, kind, point, CGMouseButton::Left)
            .ok_or("Не удалось создать события клика.")
    };
    Ok([
        event(CGEventType::LeftMouseDown)?,
        event(CGEventType::LeftMouseUp)?,
    ])
}

pub struct Pointer {
    bounds: CGRect,
    range: [f64; 2],
    state: State,
    taps: Option<Taps>,
}

impl Pointer {
    pub fn new(range: [f64; 2], taps: Option<Taps>) -> Result<Self, String> {
        let bounds = CGDisplayBounds(CGMainDisplayID());
        if bounds.size.width < 2. || bounds.size.height < 2. {
            return Err("Нет основного дисплея macOS.".into());
        }
        Ok(Self {
            bounds,
            range,
            state: State::initial(),
            taps,
        })
    }

    pub fn start(&self) {
        if self.taps.is_some() {
            let _ = writeln!(
                std::io::stdout(),
                "ВНИМАНИЕ: Play/Pause от Sony вызывает левый клик. Это может сработать и при снятии наушников. Сначала остановите режим через Control+Option."
            );
        }
        let _ = writeln!(
            std::io::stdout(),
            "Абсолютный режим · основной экран {:.0}×{:.0} · до края ±{}° / ±{}°\nСтоп: Control+Option или Ctrl+C. Новый центр: Shift+Option.\nСмотрите прямо на центр экрана и удерживайте голову спокойно около 2 с.",
            self.bounds.size.width,
            self.bounds.size.height,
            self.range[0],
            self.range[1]
        );
    }

    pub fn update(
        &mut self,
        now: Duration,
        count: usize,
        resets: usize,
        raw: Option<[i16; 6]>,
    ) -> Result<bool, String> {
        let source = CGEventSourceStateID::CombinedSessionState;
        let flags = CGEventSource::flags_state(source).bits();
        let tap = match &mut self.taps {
            Some(taps) if !stopping(flags) => taps.poll()?.map(|_| position()).transpose()?,
            _ => None,
        };
        let buttons = [
            CGMouseButton::Left,
            CGMouseButton::Right,
            CGMouseButton::Center,
        ]
        .into_iter()
        .any(|button| CGEventSource::button_state(source, button));
        let input = Frame {
            now,
            count,
            resets,
            raw,
            flags,
            buttons,
            tap,
        };
        let (next, action) = self.state.step(input, self.bounds, self.range);
        let mut out = std::io::stdout();
        match action {
            Action::Stop => return Ok(false),
            Action::Recenter => {
                if !self.state.centering {
                    let _ = writeln!(
                        out,
                        "Повторная калибровка. Отпустите клавиши и посмотрите в центр."
                    );
                }
            }
            Action::Click(point) => {
                for event in click_events(point)? {
                    CGEvent::post(CGEventTapLocation::HIDEventTap, Some(&event));
                }
                let _ = writeln!(out, "Sony · отправлен левый клик");
            }
            Action::Hold | Action::Move(_) => {
                if tap.is_some() {
                    let _ = writeln!(
                        out,
                        "Sony · клик пропущен. Удерживайте курсор на цели без нажатых клавиш."
                    );
                }
                if let Action::Move(point) = action {
                    let rc = CGWarpMouseCursorPosition(point);
                    if rc != CGError::Success {
                        return Err(format!("macOS не переместила указатель ({:#x}).", rc.0));
                    }
                }
            }
        }
        if !matches!(self.state.aim, Aim::Tracking { .. })
            && matches!(next.aim, Aim::Tracking { .. })
        {
            let _ = writeln!(out, "Центр установлен. Управление включено.");
        }
        self.state = next;
        Ok(true)
    }

    pub fn finish(&self, stopped: bool) -> Result<(), String> {
        if self.state.moves == 0 && !stopped {
            return Err(
                "Не удалось откалибровать центр. Держите голову ровно в начале сеанса.".into(),
            );
        }
        let _ = writeln!(
            std::io::stdout(),
            "Управление остановлено. Обновлений курсора: {}.",
            self.state.moves
        );
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn construct_left_click_without_posting_it() {
        let point = CGPoint::new(73., 41.);
        let [down, up] = click_events(point).unwrap();
        assert_eq!(CGEvent::r#type(Some(&down)), CGEventType::LeftMouseDown);
        assert_eq!(CGEvent::r#type(Some(&up)), CGEventType::LeftMouseUp);
        for event in [down, up] {
            assert_eq!(CGEvent::location(Some(&event)), point);
        }
    }
}

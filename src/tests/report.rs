use super::*;
use objc2_core_foundation::{CGPoint, CGSize};
use std::fs;

fn path(case: &str) -> PathBuf {
    std::env::temp_dir().join(format!("ult-report-{}-{case}.html", std::process::id()))
}

#[test]
fn report_keeps_only_processed_frames_and_never_overwrites() {
    let path = path("motion");
    let bounds = CGRect::new(CGPoint::default(), CGSize::new(1710., 1112.));
    let range = [18., 12.];
    let mut report = Report::create(Some(&path), false).unwrap();
    report.start(bounds, range);
    let mut state = State::initial();
    for i in 0..=110 {
        let frame = Frame {
            now: Duration::from_millis(i * 20),
            count: i as usize + 1,
            raw: Some([0; 6]),
            ..Frame::default()
        };
        let (next, action) = state.step(frame, bounds, range);
        report.record(frame, next, &action).unwrap();
        report.record(frame, next, &Action::Hold).unwrap();
        state = next;
    }
    let turn = Frame {
        now: Duration::from_millis(2220),
        count: 112,
        raw: Some([0, 0, -5000, 0, 0, 0]),
        ..Frame::default()
    };
    let (next, action) = state.step(turn, bounds, range);
    report.record(turn, next, &action).unwrap();
    let Action::Move(point) = action else {
        panic!("expected a right turn")
    };
    assert!(point.x > 855. && point.x < 1709.);
    report.end(Duration::from_secs(3), "Истёк таймер 3 с.");
    report.finish(None).unwrap();
    assert!(Report::create(Some(&path), false).is_err());
    let html = fs::read_to_string(&path).unwrap();
    fs::remove_file(path).unwrap();
    assert_eq!(
        html.lines()
            .filter(|l| l.starts_with('[') && l.ends_with("],"))
            .count(),
        112
    );
    assert!(html.contains(&format!(",1709,556,{},556],", point.x)));
    assert!(html.contains("Истёк таймер 3 с."));
    assert!(html.contains("duration:3000"));
    for chart in ["angleX", "angleY", "posX", "posY"] {
        assert!(html.contains(&format!(r#"<canvas id="{chart}""#)));
    }
}

#[test]
fn failure_before_the_first_frame_is_visible_and_escaped() {
    let path = path("empty");
    let mut report = Report::create(Some(&path), false).unwrap();
    report.end(Duration::ZERO, "Control+Option");
    report.finish(Some("Ошибка <script> & HID")).unwrap();
    let html = fs::read_to_string(&path).unwrap();
    fs::remove_file(path).unwrap();
    assert!(html.contains("Ошибка &lt;script&gt; &amp; HID"));
    assert!(!html.contains("{{reason}}"));
    assert!(!html.contains("Ошибка <script>"));
}

#[test]
fn report_distinguishes_click_freeze_and_ignored_tap() {
    let path = path("click");
    let bounds = CGRect::new(CGPoint::default(), CGSize::new(1710., 1112.));
    let range = [18., 12.];
    let mut report = Report::create(Some(&path), false).unwrap();
    report.start(bounds, range);
    let point = CGPoint::new(855., 556.);
    let state = State {
        anchor: Some((point, Duration::ZERO)),
        last_point: Some(point),
        last: Some(Duration::from_millis(200)),
        ..State::default()
    };
    let frame = Frame {
        now: Duration::from_millis(225),
        count: 2,
        tap: Some(point),
        ..Frame::default()
    };
    let (next, action) = state.step(frame, bounds, range);
    report.record(frame, next, &action).unwrap();
    let held = Frame {
        now: Duration::from_millis(240),
        count: 3,
        tap: None,
        ..frame
    };
    let (next, action) = next.step(held, bounds, range);
    report.record(held, next, &action).unwrap();
    let blocked = Frame {
        buttons: true,
        count: 4,
        now: Duration::from_millis(249),
        ..frame
    };
    let (next, action) = next.step(blocked, bounds, range);
    report.record(blocked, next, &action).unwrap();
    report.end(Duration::from_millis(250), "Нажаты Control+Option.");
    report.finish(None).unwrap();
    let html = fs::read_to_string(&path).unwrap();
    fs::remove_file(path).unwrap();
    for field in [
        r#"[225,2,"click",false"#,
        r#"[240,3,"freeze",false"#,
        r#"[249,4,"button",true"#,
        "Нажаты Control+Option.",
    ] {
        assert!(html.contains(field));
    }
}

#[test]
fn live_is_optional_and_does_not_replace_the_saved_report() {
    let bounds = CGRect::new(CGPoint::default(), CGSize::new(1710., 1112.));
    let range = [18., 12.];
    let mut view = Report::create(None, true).unwrap();
    view.start(bounds, range);
    assert!(view.file.is_none());
    view.finish(Some("Нет данных")).unwrap();
    let path = path("combined");
    let mut both = Report::create(Some(&path), true).unwrap();
    both.start(bounds, range);
    assert!(both.live.is_some());
    let frame = Frame {
        count: 1,
        now: Duration::from_millis(20),
        ..Frame::default()
    };
    both.record(frame, State::initial(), &Action::Hold).unwrap();
    both.end(Duration::from_secs(1), "Тест");
    both.finish(None).unwrap();
    let html = fs::read_to_string(&path).unwrap();
    fs::remove_file(path).unwrap();
    assert!(html.contains("live:false"));
    assert!(html.contains("[20,1,"));
    assert!(!html.contains("127.0.0.1"));
    assert!(!html.contains("connect-src 'self'"));
}

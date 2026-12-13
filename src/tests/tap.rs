use super::*;
use std::time::UNIX_EPOCH;

#[test]
fn reject_old_future_and_duplicated_events() {
    let wall = UNIX_EPOCH + Duration::from_secs(10);
    let now = Instant::now();
    let event = (wall, "Play");
    assert_eq!(
        filter_tap(None, event, wall, now),
        (Some(now), Some("Play"))
    );
    for stamp in [wall - MAX_AGE, wall + Duration::from_millis(1)] {
        assert_eq!(filter_tap(None, (stamp, "Play"), wall, now), (None, None));
    }
    let last = Some(now);
    assert_eq!(filter_tap(last, event, wall, now + COOLDOWN), (last, None));
    let next = now + COOLDOWN + Duration::from_millis(1);
    assert_eq!(
        filter_tap(last, event, wall, next),
        (Some(next), Some("Play"))
    );
}

#[test]
fn headset_address_requires_six_hex_pairs() {
    assert!(valid_address("11:22:33:44:55:aA"));
    for invalid in [
        "11:22:33:44:55",
        "11:22:33:44:55:gg",
        "11:22:33:44:55:+1",
        "11:22:33:44:5:aaa",
    ] {
        assert!(!valid_address(invalid));
    }
}

#[test]
fn only_a_matching_headset_command() {
    let line = "2026-12-13 14:56:39.730 Df bluetoothd[1:2] [com.apple.bluetooth:Server.Remote] Received AVRCP Play command from device 11:22:33:44:55:AA";
    let device = "11:22:33:44:55:aa";
    let (time, cmd) = parse_event(line, device).unwrap();
    assert_eq!(cmd, "Play");
    assert_eq!(
        time.duration_since(UNIX_EPOCH).unwrap().subsec_millis(),
        730
    );
    assert_eq!(parse_event(&line.replace(".730", ".bad"), device), None);
    assert_eq!(parse_event(line, "11:22:33:44:55:bb"), None);
    assert_eq!(
        parse_event(&line.replace("Play", "Pause"), device),
        Some((time, "Pause"))
    );
    assert_eq!(parse_event(&line.replace("Play", "Next"), device), None);
    assert_eq!(command("playbackState changed to Paused", device), None);
    assert!(occurred("missing timestamp").is_none());
    assert!(occurred("2026-02-31 13:15:01.100").is_none());
    assert!(occurred("2026-12-13 13:15:01.1xx").is_none());
    assert_eq!(occurred(&line.replace(".730", ".730777")), occurred(line));
}

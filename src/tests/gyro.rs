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

#[test]
fn startup_retry_requires_audio_and_runs_only_once() {
    let ms = Duration::from_millis;
    for pointing in [true, false] {
        let timing = Timing {
            retry_from: Some(0x10),
            ..Timing::default()
        };
        let empty = Samples::default();
        let (timing, early) = timing.tick(ms(1999), empty, pointing, true).unwrap();
        assert_eq!(early.retry_from, None);
        let (timing, silent) = timing.tick(ms(2000), empty, pointing, false).unwrap();
        assert!(silent.start_silence);
        assert_eq!(silent.retry_from, None);
        let (timing, retry) = timing.tick(ms(2300), empty, pointing, true).unwrap();
        assert_eq!(retry.retry_from, Some(0x10));
        assert_eq!(
            timing
                .tick(ms(4900), empty, pointing, true)
                .unwrap()
                .1
                .retry_from,
            None
        );
        assert_eq!(
            timing.tick(ms(5001), empty, pointing, true).is_err(),
            pointing
        );
    }
}

#[test]
fn startup_ignores_frozen_data_and_leaves_existing_sessions_alone() {
    let frozen = (0..100).fold(Samples::default(), |s, _| s.record(Some(([0; 6], 1))));
    let live = frozen.record(Some(([12; 6], 1)));
    assert_eq!(frozen.motion(), None);
    assert_eq!(live.motion(), Some([12; 6]));
    let tick = |t: Timing, samples| t.tick(Duration::from_secs(2), samples, true, true).unwrap();
    let ours = Timing {
        retry_from: Some(0),
        ..Timing::default()
    };
    assert_eq!(tick(ours, frozen).1.retry_from, Some(0));
    assert_eq!(tick(Timing::default(), frozen).1.retry_from, None);
    let (active, actions) = tick(ours, live);
    assert_eq!(actions.retry_from, None);
    assert_eq!(active.retry_from, None);
    assert_eq!(
        active
            .tick(Duration::from_secs(6), live, true, true)
            .unwrap()
            .1
            .retry_from,
        None
    );
    assert!(
        active
            .tick(Duration::from_secs(8), live, true, true)
            .is_err()
    );
}

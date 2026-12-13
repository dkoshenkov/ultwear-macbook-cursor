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

use super::*;

#[test]
fn diagnostic_messages() {
    assert!(describe(MDR, &[0xa5, 1, 0, 2, 0]).contains("пауза"));
    assert!(describe(MDR, &[0xa9, 1, 1, 0, 1, 0, 1, 0]).contains("параметры"));
    assert!(describe(MDR, &[0xd7, 0xd2, 0, 0]).contains("вкл"));
    assert!(describe(MDR, &[0xd1, 0xd2, 0, 1, 255]).contains("префикс"));
    assert!(describe(MDR2, &[7, 0, 1, 0x42, 0]).contains("[42]"));
}

#[test]
fn wire_format_and_fragmentation() {
    let version = frame(MDR, 0, &[0, 0]);
    assert_eq!(version, [0x3e, 0x0c, 0, 0, 0, 0, 2, 0, 0, 0x0e, 0x3c]);
    assert_eq!(frame(ACK, 1, &[]), [0x3e, 1, 1, 0, 0, 0, 0, 2, 0x3c]);
    let buf = frame(MDR, 1, &[END, ESC, START])
        .chunks(1)
        .fold(Buffer::default(), Buffer::feed);
    assert_eq!(&buf.packets[0][6..], &[END, ESC, START]);
    let mut bad = version.clone();
    bad[9] = 0;
    let buf = buf.feed(&[bad, version.clone(), version].concat());
    assert_eq!(buf.invalid, 1);
    assert_eq!(buf.packets.len(), 3);
    assert!(decode(&[0, 0, 0, 0, 0, 1, 1]).is_none());
    assert!(decode(&[0, 0, 0, 0, 0, 0, ESC]).is_none());
}

#[test]
fn incomplete_frame_can_resume_but_corruption_is_remembered() {
    let packet = frame(MDR, 0, &[0, 0]);
    let (start, end) = packet.split_at(5);
    let partial = Buffer::default().feed(start);
    assert!(partial.validate().is_err());
    let complete = partial.feed(end);
    assert!(complete.validate().is_ok());
    let interrupted = complete.feed(start).feed(&packet);
    assert_eq!(interrupted.packets.len(), 2);
    assert_eq!(interrupted.invalid, 1);
    assert!(interrupted.validate().is_err());
}

#[test]
fn only_a_matching_response_ends_a_query() {
    let expected = Some((MDR, [0x23, 0]));
    let packet = |kind, payload: &[u8]| {
        let wire = frame(kind, 1, payload);
        decode(&wire[1..wire.len() - 1]).unwrap()
    };
    let charge = packet(MDR, &[0x23, 0, 94, 0]);
    let result = reply(&charge, expected).unwrap();
    assert_eq!(result.ack, Some(0));
    assert!(result.matched);
    assert!(reply(&packet(ACK, &[]), expected).is_none());
    assert!(
        !reply(&packet(MDR2, &[0x23, 0, 94, 0]), expected)
            .unwrap()
            .matched
    );
    assert!(!reply(&packet(MDR, &[0x23, 0]), expected).unwrap().matched);
    assert_eq!(reply(&packet(0x20, &[]), None).unwrap().ack, None);
}

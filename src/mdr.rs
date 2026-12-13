// Sony MDR v2 over RFCOMM. Only diagnostic GETs and transport ACKs.
use objc2::{AllocAnyThread, DefinedClass, define_class, msg_send, rc::autoreleasepool};
use objc2_foundation::{NSDate, NSObject, NSRunLoop};
use objc2_io_bluetooth::{
    IOBluetoothDevice, IOBluetoothRFCOMMChannel as Channel, IOBluetoothRFCOMMChannelDelegate,
};
use std::{
    ffi::c_void,
    sync::Mutex,
    time::{Duration, Instant},
};

const START: u8 = 0x3e;
const END: u8 = 0x3c;
const ESC: u8 = 0x3d;
const ACK: u8 = 1;
const MDR: u8 = 0x0c;
const MDR2: u8 = 0x0e;

fn frame(kind: u8, seq: u8, payload: &[u8]) -> Vec<u8> {
    let mut raw = vec![kind, seq];
    raw.extend((payload.len() as u32).to_be_bytes());
    raw.extend(payload);
    raw.push(raw.iter().copied().fold(0, u8::wrapping_add));
    let mut out = vec![START];
    for b in raw {
        match b {
            START | END | ESC => out.extend([ESC, b & !0x10]),
            _ => out.push(b),
        }
    }
    out.push(END);
    out
}

fn decode(bytes: &[u8]) -> Option<Vec<u8>> {
    let mut raw = Vec::new();
    let mut iter = bytes.iter().copied();
    while let Some(b) = iter.next() {
        raw.push(if b == ESC {
            let code = iter.next()?;
            if !matches!(code, 0x2c..=0x2e) {
                return None;
            }
            code | 0x10
        } else {
            b
        });
    }
    let sum = raw.pop()?;
    let size = u32::from_be_bytes(raw.get(2..6)?.try_into().ok()?) as usize;
    (size == raw.len() - 6 && raw[1] <= 1 && sum == raw.iter().copied().fold(0, u8::wrapping_add))
        .then_some(raw)
}

#[derive(Default)]
struct Buffer {
    pending: Vec<u8>,
    packets: Vec<Vec<u8>>,
    invalid: usize,
    in_frame: bool,
}

impl Buffer {
    // Consume each chunk and reuse the owned vectors across callbacks.
    fn feed(self, data: &[u8]) -> Self {
        data.iter().copied().fold(self, |mut buf, b| {
            match b {
                START => {
                    buf.invalid += usize::from(buf.in_frame);
                    buf.pending.clear();
                    buf.in_frame = true;
                }
                END if buf.in_frame => {
                    buf.in_frame = false;
                    if let Some(packet) = decode(&buf.pending) {
                        buf.packets.push(packet);
                    } else {
                        buf.invalid += 1;
                    }
                }
                _ if !buf.in_frame => buf.invalid += 1,
                _ if buf.pending.len() >= 65536 => {
                    buf.invalid += 1;
                    buf.in_frame = false;
                }
                _ => buf.pending.push(b),
            }
            buf
        })
    }
}

define_class!(
    // NSObject delegate. Data is copied during the callback, never held by pointer.
    #[unsafe(super = NSObject)]
    #[ivars = Mutex<Buffer>]
    struct Receiver;

    unsafe impl IOBluetoothRFCOMMChannelDelegate for Receiver {
        #[unsafe(method(rfcommChannelData:data:length:))]
        unsafe fn data(&self, _: Option<&Channel>, ptr: *mut c_void, len: usize) {
            if !ptr.is_null() && len != 0 {
                // IOBluetooth guarantees the buffer for the duration of this call.
                let bytes = unsafe { std::slice::from_raw_parts(ptr.cast::<u8>(), len) };
                let mut buffer = self.ivars().lock().unwrap();
                *buffer = std::mem::take(&mut *buffer).feed(bytes);
            }
        }
    }
);

fn send(ch: &Channel, mut bytes: Vec<u8>) -> Result<(), String> {
    // All outbound frames fit in a single RFCOMM packet and live until writeSync returns.
    let rc = unsafe { ch.writeSync_length(bytes.as_mut_ptr().cast(), bytes.len() as u16) };
    if rc != 0 {
        return Err(format!("Ошибка отправки RFCOMM: {rc:#x}"));
    }
    Ok(())
}

fn describe(kind: u8, data: &[u8]) -> String {
    match (kind, data) {
        (MDR, [0x01, 0, ..]) => format!("протокол {data:02x?}"),
        (MDR, [0x23, 0, charge, _, ..]) => format!("заряд {charge}%"),
        (MDR | MDR2, [0x07, 0, n, pairs @ ..]) if pairs.len() == *n as usize * 2 => {
            let ids: Vec<_> = pairs.iter().step_by(2).copied().collect();
            format!("функции ({n}) {ids:02x?}")
        }
        (MDR, [0xd1, slot, 0, _, n, name @ ..])
            if name.get(..*n as usize) == Some(b"TOUCH_PANEL_SETTING") =>
        {
            format!("слот {slot:02x}: TOUCH_PANEL_SETTING (вкл/выкл)")
        }
        (MDR, [0xd7, slot, 0, on @ 0..=1]) => {
            format!("слот {slot:02x}: {}", if *on == 0 { "вкл" } else { "выкл" })
        }
        (MDR, [0xa5, 1, _, state, ..]) => {
            let label = match state {
                1 => "играет",
                2 => "пауза",
                3 => "остановлено",
                _ => "неизвестно",
            };
            format!("a5 01 · воспроизведение ({label})")
        }
        (MDR, [0xa9, 1, ..]) => "a9 01 · параметры воспроизведения".into(),
        (MDR, [0xa9, 0x20, level, ..]) => format!("a9 20 · громкость {level}"),
        // Limit output for unknown messages, e.g. strings with track metadata.
        _ => format!("префикс {:02x?}", &data[..data.len().min(8)]),
    }
}

type Expected = (u8, [u8; 2]);

#[derive(Debug, PartialEq)]
struct Reply<'a> {
    kind: u8,
    payload: &'a [u8],
    ack: Option<u8>,
    matched: bool,
}

// Checksum and length are already verified by decode. Never acknowledge an ACK.
fn reply(packet: &[u8], expected: Option<Expected>) -> Option<Reply<'_>> {
    let &[kind, seq, _, _, _, _, ref payload @ ..] = packet else {
        return None;
    };
    if kind == ACK {
        return None;
    }
    let mdr = matches!(kind, MDR | MDR2);
    Some(Reply {
        kind,
        payload,
        ack: mdr.then_some(seq ^ 1),
        matched: mdr
            && expected.is_some_and(|(table, prefix)| {
                kind == table && payload.starts_with(&prefix) && payload.len() >= 4
            }),
    })
}

// Read mode stops on a matching reply. Observation mode runs the full interval.
fn receive(
    ch: &Channel,
    receiver: &Receiver,
    duration: Duration,
    expected: Option<Expected>,
) -> Result<usize, String> {
    let start = Instant::now();
    let run_loop = NSRunLoop::currentRunLoop();
    let mut count = 0;
    while start.elapsed() < duration {
        autoreleasepool(|_| run_loop.runUntilDate(&NSDate::dateWithTimeIntervalSinceNow(0.01)));
        if !unsafe { ch.isOpen() } {
            return Err("Канал Sony закрылся.".into());
        }
        let packets = std::mem::take(&mut receiver.ivars().lock().unwrap().packets);
        let mut replies = packets.iter().filter_map(|p| reply(p, expected));
        let (total, matched) = replies.try_fold((count, false), |(n, matched), response| {
            let Reply {
                kind, payload, ack, ..
            } = response;
            if let Some(seq) = ack {
                send(ch, frame(ACK, seq, &[]))?;
            }
            println!(
                "  +{:6} мс  {kind:02x}  {:3} Б  {}",
                start.elapsed().as_millis(),
                payload.len(),
                describe(kind, payload)
            );
            Ok::<_, String>((n + 1, matched || response.matched))
        })?;
        count = total;
        if matched {
            return Ok(count);
        }
    }
    if let Some((table, prefix)) = expected {
        return Err(format!(
            "Нет ответа Sony {table:02x} {prefix:02x?}. Наблюдение не подтверждено."
        ));
    }
    Ok(count)
}

fn session(ch: &Channel, receiver: &Receiver, seconds: u64) -> Result<(), String> {
    // WH-ULT900N GETs. Read both the name and value of D2 to expose firmware changes.
    const CHARGE: (u8, &[u8]) = (MDR, &[0x22, 0]);
    const CHECKS: [(u8, &[u8]); 6] = [
        (MDR, &[0, 0]),
        (MDR, &[6, 0]),
        (MDR2, &[6, 0]),
        (MDR, &[0xd0, 0xd2, 1]),
        (MDR, &[0xd6, 0xd2]),
        CHARGE,
    ];
    let query = |seq, (kind, request): (u8, &[u8])| -> Result<u8, String> {
        send(ch, frame(kind, seq, request))?;
        receive(
            ch,
            receiver,
            Duration::from_secs(3),
            Some((kind, [request[0] + 1, request[1]])),
        )?;
        Ok(seq ^ 1)
    };
    println!("Проверка протокола, функций и панели ULT WEAR");
    let seq = CHECKS.into_iter().try_fold(0, query)?;
    println!("СТАРТ. Наблюдение {seconds} с. Проведите пальцем по правой чашке.");
    let n = receive(ch, receiver, Duration::from_secs(seconds), None)?;
    println!("СТОП. Пакетов вне контрольных запросов (без ACK): {n}.");
    println!("Проверка заряда после теста");
    query(seq, CHARGE)?;
    let buf = receiver.ivars().lock().unwrap();
    if buf.invalid != 0 || buf.in_frame {
        return Err(format!(
            "Есть неполные или повреждённые данные (ошибок: {}).",
            buf.invalid
        ));
    }
    println!("Канал ответил до и после теста.");
    Ok(())
}

pub fn listen(device: &IOBluetoothDevice, id: u8, seconds: u64) -> Result<(), String> {
    let this = Receiver::alloc().set_ivars(Mutex::default());
    // NSObject init, then keep the delegate alive until the channel is detached.
    let receiver: objc2::rc::Retained<Receiver> = unsafe { msg_send![super(this), init] };
    let mut channel = None;
    let rc = unsafe {
        device.openRFCOMMChannelSync_withChannelID_delegate(Some(&mut channel), id, Some(&receiver))
    };
    if rc != 0 {
        return Err(format!(
            "Не удалось открыть RFCOMM {id}: {rc:#x}. Возможно, канал занят Sony Sound Connect."
        ));
    }
    let ch = channel.ok_or("Канал отсутствует.")?;
    let result = session(&ch, &receiver, seconds);
    // Close only our RFCOMM link, never the headset's audio/baseband connection.
    unsafe {
        ch.setDelegate(None);
        ch.closeChannel();
    }
    result
}

#[cfg(test)]
mod tests {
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
}

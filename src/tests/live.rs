use super::*;
use std::io::{BufRead, BufReader};

fn connect(url: &str, endpoint: &str) -> TcpStream {
    let (host, path) = url
        .strip_prefix("http://")
        .unwrap()
        .split_once('/')
        .unwrap();
    let mut socket = TcpStream::connect(host).unwrap();
    socket
        .set_read_timeout(Some(Duration::from_secs(3)))
        .unwrap();
    write!(
        socket,
        "GET /{path}{endpoint} HTTP/1.1\r\nHost: {host}\r\n\r\n"
    )
    .unwrap();
    socket
}

fn next_event(stream: &mut BufReader<TcpStream>) -> String {
    let mut message = String::new();
    loop {
        let mut line = String::new();
        assert_ne!(stream.read_line(&mut line).unwrap(), 0);
        if line.trim().is_empty() {
            return message;
        }
        message.push_str(&line);
    }
}

#[test]
fn live_view_replays_only_the_window_and_closes_with_the_session() {
    let live = Live::bind().unwrap();
    let url = live.url.clone();
    let address = url
        .strip_prefix("http://")
        .unwrap()
        .split('/')
        .next()
        .unwrap();
    assert!(address.starts_with("127.0.0.1:"));
    live.start("test page".into());
    let mut page = String::new();
    connect(&url, "").read_to_string(&mut page).unwrap();
    assert!(page.ends_with("test page"));
    let mut absent = String::new();
    connect(&format!("http://{address}/"), "")
        .read_to_string(&mut absent)
        .unwrap();
    assert!(absent.starts_with("HTTP/1.1 404"));
    let mut stream = BufReader::new(connect(&url, "events"));
    assert!(next_event(&mut stream).contains("text/event-stream"));
    assert!(next_event(&mut stream).contains("data: []"));
    live.record(0, "[0]".into());
    assert!(next_event(&mut stream).contains("data: [[0]]"));
    live.record(10_001, "[10001]".into());
    assert!(next_event(&mut stream).contains("data: [[10001]]"));
    drop(stream);
    let mut reopened = BufReader::new(connect(&url, "events"));
    assert!(next_event(&mut reopened).contains("text/event-stream"));
    assert_eq!(
        next_event(&mut reopened),
        "event: history\ndata: [[10001]]\n"
    );
    live.record(10_200, "[10200]".into());
    live.finish("Таймер\nзавершён");
    assert!(next_event(&mut reopened).contains("data: [[10200]]"));
    assert_eq!(
        next_event(&mut reopened),
        "event: end\ndata: Таймер завершён\n"
    );
    assert!(TcpStream::connect(address).is_err());
}

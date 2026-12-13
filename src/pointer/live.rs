// A read-only loopback view. Only the worker touches sockets. A slow browser
// can lose live frames but cannot delay State::step or truncate the file report.
use std::{
    collections::VecDeque,
    fs::File,
    io::{self, Read, Write},
    net::{Ipv4Addr, TcpListener, TcpStream},
    sync::mpsc::{self, Receiver, RecvTimeoutError, SyncSender},
    thread::{self, JoinHandle},
    time::{Duration, Instant},
};

const PERIOD: Duration = Duration::from_millis(100);
const WINDOW_MS: u128 = 10_000;

enum Message {
    Page(String),
    Row(u128, String),
    End(String),
}

pub(super) struct Live {
    url: String,
    tx: SyncSender<Message>,
    worker: JoinHandle<()>,
}

impl Live {
    pub(super) fn bind() -> io::Result<Self> {
        let listener = TcpListener::bind((Ipv4Addr::LOCALHOST, 0))?;
        listener.set_nonblocking(true)?;
        let host = listener.local_addr()?.to_string();
        let mut bytes = [0; 16];
        File::open("/dev/urandom")?.read_exact(&mut bytes)?;
        let path = format!("/{:032x}/", u128::from_be_bytes(bytes));
        let url = format!("http://{host}{path}");
        let (tx, rx) = mpsc::sync_channel(128);
        let worker = thread::Builder::new()
            .name("ult-live".into())
            .spawn(move || {
                if let Ok(Message::Page(page)) = rx.recv() {
                    serve(&listener, &host, &path, &page, &rx);
                }
            })?;
        Ok(Self { url, tx, worker })
    }

    pub(super) fn start(&self, page: String) {
        let _ = self.tx.send(Message::Page(page));
        let _ = writeln!(io::stdout(), "График в реальном времени · {}", self.url);
        #[cfg(not(test))]
        {
            let url = self.url.clone();
            let _ = thread::Builder::new()
                .name("ult-browser".into())
                .spawn(move || {
                    let result = std::process::Command::new("/usr/bin/open")
                        .arg(url)
                        .status();
                    if !result.is_ok_and(|s| s.success()) {
                        eprintln!("Не удалось открыть браузер. Откройте ссылку из терминала.");
                    }
                });
        }
    }

    pub(super) fn record(&self, ms: u128, row: String) {
        let _ = self.tx.try_send(Message::Row(ms, row));
    }

    pub(super) fn finish(self, reason: &str) {
        let _ = self
            .tx
            .send(Message::End(reason.replace(['\n', '\r'], " ")));
        let _ = self.worker.join();
    }
}

fn serve(listener: &TcpListener, host: &str, path: &str, page: &str, rx: &Receiver<Message>) {
    let mut history: VecDeque<(u128, String)> = VecDeque::new();
    let mut pending = Vec::new();
    let mut clients: Vec<TcpStream> = Vec::new();
    let mut sent = Instant::now();
    loop {
        let end = match rx.recv_timeout(Duration::from_millis(12)) {
            Ok(Message::Row(ms, row)) => {
                pending.push((ms, row));
                None
            }
            Ok(Message::End(reason)) => Some(reason),
            Err(RecvTimeoutError::Disconnected) => return,
            _ => None,
        };
        if sent.elapsed() >= PERIOD || end.is_some() {
            if let Some(&(now, _)) = pending.last() {
                let update = batch("message", pending.iter());
                clients.retain_mut(|s| s.write_all(update.as_bytes()).is_ok());
                history.extend(pending.drain(..));
                while history
                    .front()
                    .is_some_and(|(t, _)| now.saturating_sub(*t) > WINDOW_MS)
                    || history.len() > 1500
                {
                    history.pop_front();
                }
            }
            sent = Instant::now();
        }
        if let Some(reason) = end {
            for mut stream in clients {
                let _ = write!(stream, "event: end\ndata: {reason}\n\n");
            }
            return;
        }
        if let Ok((mut stream, _)) = listener.accept()
            && matches!(respond(&mut stream, host, path, page), Ok(true))
            && stream
                .write_all(batch("history", history.iter()).as_bytes())
                .is_ok()
        {
            if clients.len() == 4 {
                let mut old = clients.remove(0);
                let _ = old
                    .write_all("event: end\ndata: График открыт в другой вкладке.\n\n".as_bytes());
            }
            clients.push(stream);
        }
    }
}

fn batch<'a>(event: &str, rows: impl Iterator<Item = &'a (u128, String)>) -> String {
    let data = rows
        .map(|(_, row)| row.as_str())
        .collect::<Vec<_>>()
        .join(",");
    format!("event: {event}\ndata: [{data}]\n\n")
}

// Only two exact GET routes, with a session-specific path and local Host.
fn respond(stream: &mut TcpStream, host: &str, path: &str, page: &str) -> io::Result<bool> {
    stream.set_nonblocking(false)?;
    stream.set_read_timeout(Some(PERIOD))?;
    stream.set_write_timeout(Some(PERIOD))?;
    let mut buf = [0; 8192];
    let mut n = 0;
    let start = Instant::now();
    while n < buf.len() && start.elapsed() < PERIOD {
        let read = stream.read(&mut buf[n..])?;
        if read == 0 {
            return Ok(false);
        }
        n += read;
        if buf[..n].ends_with(b"\r\n\r\n") {
            break;
        }
    }
    let req = std::str::from_utf8(&buf[..n]).unwrap_or("");
    let mut lines = req.lines();
    let first = lines.next().unwrap_or("");
    let mut local = false;
    for (name, value) in lines.filter_map(|l| l.split_once(':')) {
        if name.eq_ignore_ascii_case("host") {
            if local || value.trim() != host {
                return Ok(false);
            }
            local = true;
        }
        if name.eq_ignore_ascii_case("origin") && value.trim() != format!("http://{host}") {
            return Ok(false);
        }
    }
    let events = first == format!("GET {path}events HTTP/1.1");
    if !local || !req.ends_with("\r\n\r\n") || (!events && first != format!("GET {path} HTTP/1.1"))
    {
        stream.write_all(
            b"HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n",
        )?;
        return Ok(false);
    }
    let kind = if events {
        "text/event-stream"
    } else {
        "text/html"
    };
    write!(
        stream,
        "HTTP/1.1 200 OK\r\nContent-Type: {kind}; charset=utf-8\r\nCache-Control: no-store\r\nReferrer-Policy: no-referrer\r\nX-Frame-Options: DENY\r\nX-Content-Type-Options: nosniff\r\nConnection: close\r\n\r\n"
    )?;
    if !events {
        stream.write_all(page.as_bytes())?
    }
    Ok(events)
}

#[cfg(test)]
#[path = "../tests/live.rs"]
mod tests;

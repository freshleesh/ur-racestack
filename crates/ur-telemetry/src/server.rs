//! Car-side telemetry server (used by `pitwall_bridge`). std only, no ROS.
//!
//! * TCP on `bind` (default `0.0.0.0:7400`); any number of viewers up to `max_clients`
//!   connect, disconnect and reconnect at will.
//! * Every client gets the static frames (meta, track, map) on connect, then the stream.
//! * **Latest-wins**: per client, every channel (car state per car, stack per car,
//!   obstacles per car, scan per car, statics) has a single slot. A new frame replaces an
//!   unsent one (counted as dropped), so a slow link drops frames instead of queueing them.
//!   Events, acks and pongs go to a small bounded FIFO. The socket send buffer is kept
//!   small, so at most a few hundred ms of data can wait in the kernel.
//! * **Rate limits** per channel ([`Rates`]), applied once in [`Server::publish`].
//! * Never blocks the caller beyond short mutex sections: encoding happens once per frame,
//!   sockets are written by one writer thread per client, the recording by its own thread
//!   through a bounded channel (full = frame dropped from the recording, counted).
//! * **Credit flow control**: TCP acknowledges data once it is in the receiver's kernel
//!   buffer, so a slow link would otherwise fill those (autotuned, MB-sized) buffers and the
//!   lag would grow without bound. Viewers report the bytes they have read
//!   ([`ClientMsg::Credit`]); the writer keeps at most `window` unacknowledged bytes in
//!   flight and otherwise waits, while the slots keep only the newest frames. The lag is
//!   then bounded by about `window / link rate`.
//! * Threads run at nice +10.
//! * Commands: only the ones named in `allow_commands`, only from clients whose hello
//!   carried the configured token. Accepted commands are handed to the owner through the
//!   channel returned by [`Server::start`]; the owner checks its own interlocks and answers
//!   with [`Server::ack`]. Every command and its result is logged and recorded.

use crate::file::Writer;
use crate::{
    encode, read_frame, wall_time, ClientHello, ClientMsg, Command, CommandAck, Event, LinkStats,
    Msg, Pong, ServerHello, PROTOCOL_VERSION,
};
use std::collections::{BTreeMap, HashMap, VecDeque};
use std::io::{self, Write};
use std::net::{Shutdown, TcpListener, TcpStream};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{self, Receiver, SyncSender, TrySendError};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, Instant};

/// Maximum rates [Hz]; 0 disables a channel.
#[derive(Debug, Clone)]
pub struct Rates {
    pub car: f64,
    pub stack: f64,
    pub obstacles: f64,
    pub scan: f64,
}

impl Default for Rates {
    fn default() -> Self {
        Self {
            car: 50.0,
            stack: 10.0,
            obstacles: 10.0,
            scan: 0.0,
        }
    }
}

#[derive(Debug, Clone)]
pub struct ServerConfig {
    pub bind: String,
    /// Car / session name sent in the hello.
    pub car: String,
    /// Shared token. Empty: no client can authenticate, so commands are always refused.
    pub token: String,
    /// Also require the token for telemetry (default: telemetry is open, read-only).
    pub telemetry_needs_token: bool,
    /// Command names accepted (`initial_pose`); empty = commands off.
    pub allow_commands: Vec<String>,
    pub max_clients: usize,
    pub rates: Rates,
    /// Requested socket send buffer [bytes] (Linux doubles it).
    pub sndbuf: usize,
    /// A client whose socket accepts nothing for this long is dropped.
    pub write_timeout: Duration,
    /// Unacknowledged bytes allowed in flight per client (credit window).
    pub window: u64,
    /// Record the stream to this `.urtel` file.
    pub record: Option<PathBuf>,
}

impl Default for ServerConfig {
    fn default() -> Self {
        Self {
            bind: format!("0.0.0.0:{}", crate::DEFAULT_PORT),
            car: "car".into(),
            token: String::new(),
            telemetry_needs_token: false,
            allow_commands: Vec::new(),
            max_clients: 8,
            rates: Rates::default(),
            sndbuf: 32 * 1024,
            write_timeout: Duration::from_secs(3),
            window: 16 * 1024,
            record: None,
        }
    }
}

/// An authenticated, allowed command waiting for the owner's decision.
#[derive(Debug, Clone)]
pub struct CommandIn {
    pub client: u64,
    pub client_name: String,
    pub id: u32,
    pub cmd: Command,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
enum Kind {
    Meta,
    Track,
    Map,
    Car,
    Stack,
    Obstacles,
    Scan,
    Metrics,
}

type Key = (Kind, String);
type Frame = Arc<[u8]>;

const QUEUE_CAP: usize = 256;

struct Out {
    latest: BTreeMap<Key, Frame>,
    queue: VecDeque<Frame>,
    closed: bool,
}

struct Client {
    id: u64,
    name: String,
    authenticated: bool,
    out: Mutex<Out>,
    cv: Condvar,
    sent: AtomicU64,
    dropped: AtomicU64,
    bytes: AtomicU64,
    /// Bytes the client reported as read (credit).
    acked: AtomicU64,
}

impl Client {
    fn push_latest(&self, key: Key, f: Frame) {
        let mut o = self.out.lock().unwrap();
        if o.latest.insert(key, f).is_some() {
            self.dropped.fetch_add(1, Ordering::Relaxed);
        }
        self.cv.notify_one();
    }

    fn push_queue(&self, f: Frame) {
        let mut o = self.out.lock().unwrap();
        if o.queue.len() >= QUEUE_CAP {
            o.queue.pop_front();
            self.dropped.fetch_add(1, Ordering::Relaxed);
        }
        o.queue.push_back(f);
        self.cv.notify_one();
    }

    fn close(&self) {
        self.out.lock().unwrap().closed = true;
        self.cv.notify_all();
    }
}

struct Hub {
    cfg: ServerConfig,
    clients: Mutex<Vec<Arc<Client>>>,
    statics: Mutex<BTreeMap<Key, Frame>>,
    last: Mutex<HashMap<Key, Instant>>,
    rec: Option<SyncSender<Frame>>,
    rec_dropped: AtomicU64,
    cmd_tx: SyncSender<CommandIn>,
    next_id: AtomicU64,
    published: AtomicU64,
    rate_limited: AtomicU64,
    stop: AtomicBool,
}

/// Handle to a running server. Dropping it stops accepting and closes the clients.
pub struct Server {
    hub: Arc<Hub>,
    pub local_addr: std::net::SocketAddr,
}

#[derive(Debug, Clone, Default)]
pub struct ServerStats {
    pub clients: usize,
    pub published: u64,
    pub rate_limited: u64,
    pub recording_dropped: u64,
    /// `(name, sent, dropped)` per client.
    pub per_client: Vec<(String, u64, u64)>,
}

fn key_of(m: &Msg) -> Option<Key> {
    Some(match m {
        Msg::Meta(_) => (Kind::Meta, String::new()),
        Msg::Track(_) => (Kind::Track, String::new()),
        Msg::Map(_) => (Kind::Map, String::new()),
        Msg::Car(c) => (Kind::Car, c.car.clone()),
        Msg::Stack(s) => (Kind::Stack, s.car.clone()),
        Msg::Obstacles(o) => (Kind::Obstacles, o.car.clone()),
        Msg::Scan(s) => (Kind::Scan, s.car.clone()),
        Msg::Metrics(m) => (Kind::Metrics, m.car.clone()),
        _ => return None,
    })
}

fn is_static(k: Kind) -> bool {
    matches!(k, Kind::Meta | Kind::Track | Kind::Map)
}

/// Lowers the calling thread's priority (nice +10). Linux applies `setpriority` to a TID.
fn lower_priority() {
    #[cfg(target_os = "linux")]
    unsafe {
        let tid = libc::syscall(libc::SYS_gettid) as libc::id_t;
        libc::setpriority(libc::PRIO_PROCESS, tid, 10);
    }
}

fn set_sndbuf(s: &TcpStream, bytes: usize) {
    #[cfg(unix)]
    unsafe {
        use std::os::fd::AsRawFd;
        let v: libc::c_int = bytes.min(i32::MAX as usize) as libc::c_int;
        libc::setsockopt(
            s.as_raw_fd(),
            libc::SOL_SOCKET,
            libc::SO_SNDBUF,
            (&v as *const libc::c_int).cast(),
            std::mem::size_of::<libc::c_int>() as libc::socklen_t,
        );
    }
}

impl Server {
    /// Binds and starts the accept thread (and the recorder). The receiver gets the
    /// commands that passed authentication and the allowlist; answer each with
    /// [`Server::ack`]. Without `allow_commands` nothing ever arrives on it.
    pub fn start(cfg: ServerConfig) -> io::Result<(Server, Receiver<CommandIn>)> {
        let listener = TcpListener::bind(&cfg.bind)?;
        let local_addr = listener.local_addr()?;
        let (cmd_tx, cmd_rx) = mpsc::sync_channel(16);
        let rec = match &cfg.record {
            Some(p) => {
                let mut w = Writer::create(p)?;
                let (tx, rx) = mpsc::sync_channel::<Frame>(8192);
                std::thread::Builder::new()
                    .name("pitwall-rec".into())
                    .spawn(move || {
                        lower_priority();
                        let mut last_flush = Instant::now();
                        loop {
                            match rx.recv_timeout(Duration::from_millis(500)) {
                                Ok(f) => {
                                    if w.write_raw(&f).is_err() {
                                        break;
                                    }
                                }
                                Err(mpsc::RecvTimeoutError::Timeout) => {}
                                Err(mpsc::RecvTimeoutError::Disconnected) => break,
                            }
                            if last_flush.elapsed() > Duration::from_secs(1) {
                                let _ = w.flush();
                                last_flush = Instant::now();
                            }
                        }
                        let _ = w.flush();
                    })?;
                Some(tx)
            }
            None => None,
        };
        let hub = Arc::new(Hub {
            cfg,
            clients: Mutex::new(Vec::new()),
            statics: Mutex::new(BTreeMap::new()),
            last: Mutex::new(HashMap::new()),
            rec,
            rec_dropped: AtomicU64::new(0),
            cmd_tx,
            next_id: AtomicU64::new(1),
            published: AtomicU64::new(0),
            rate_limited: AtomicU64::new(0),
            stop: AtomicBool::new(false),
        });
        let h = hub.clone();
        std::thread::Builder::new()
            .name("pitwall-accept".into())
            .spawn(move || {
                lower_priority();
                for s in listener.incoming() {
                    if h.stop.load(Ordering::Relaxed) {
                        break;
                    }
                    let Ok(s) = s else { continue };
                    let h2 = h.clone();
                    let _ = std::thread::Builder::new()
                        .name("pitwall-client".into())
                        .spawn(move || handle_client(h2, s));
                }
            })?;
        Ok((Server { hub, local_addr }, cmd_rx))
    }

    /// Rate-limits, encodes once and hands the frame to every client and the recorder.
    /// Returns false when the frame was rate-limited away.
    pub fn publish(&self, m: &Msg) -> bool {
        let h = &self.hub;
        let key = key_of(m);
        if let Some(k) = &key {
            let hz = match k.0 {
                Kind::Car => h.cfg.rates.car,
                Kind::Stack | Kind::Metrics => h.cfg.rates.stack,
                Kind::Obstacles => h.cfg.rates.obstacles,
                Kind::Scan => h.cfg.rates.scan,
                _ => f64::INFINITY,
            };
            if hz <= 0.0 {
                return false;
            }
            if hz.is_finite() {
                let now = Instant::now();
                let mut last = h.last.lock().unwrap();
                if let Some(t) = last.get(k) {
                    // 5 % slack so a source at exactly the limit is not halved by jitter.
                    if now.duration_since(*t).as_secs_f64() < 0.95 / hz {
                        h.rate_limited.fetch_add(1, Ordering::Relaxed);
                        return false;
                    }
                }
                last.insert(k.clone(), now);
            }
        }
        let f: Frame = encode(m).into();
        h.published.fetch_add(1, Ordering::Relaxed);
        if let Some(k) = &key {
            if is_static(k.0) {
                h.statics.lock().unwrap().insert(k.clone(), f.clone());
            }
        }
        for c in h.clients.lock().unwrap().iter() {
            match &key {
                Some(k) => c.push_latest(k.clone(), f.clone()),
                None => c.push_queue(f.clone()),
            }
        }
        self.record(f);
        true
    }

    fn record(&self, f: Frame) {
        if let Some(tx) = &self.hub.rec {
            if let Err(TrySendError::Full(_)) = tx.try_send(f) {
                self.hub.rec_dropped.fetch_add(1, Ordering::Relaxed);
            }
        }
    }

    /// Answers a command: the ack goes to the client that sent it; a `command` event goes
    /// to every client, the recording and stderr (the node's log).
    pub fn ack(&self, cmd: &CommandIn, ok: bool, message: &str) {
        ack_inner(
            &self.hub,
            cmd.client,
            &cmd.client_name,
            cmd.id,
            &cmd.cmd,
            ok,
            message,
        );
    }

    pub fn stats(&self) -> ServerStats {
        let h = &self.hub;
        let cl = h.clients.lock().unwrap();
        ServerStats {
            clients: cl.len(),
            published: h.published.load(Ordering::Relaxed),
            rate_limited: h.rate_limited.load(Ordering::Relaxed),
            recording_dropped: h.rec_dropped.load(Ordering::Relaxed),
            per_client: cl
                .iter()
                .map(|c| {
                    (
                        c.name.clone(),
                        c.sent.load(Ordering::Relaxed),
                        c.dropped.load(Ordering::Relaxed),
                    )
                })
                .collect(),
        }
    }
}

impl Drop for Server {
    fn drop(&mut self) {
        self.hub.stop.store(true, Ordering::Relaxed);
        for c in self.hub.clients.lock().unwrap().drain(..) {
            c.close();
        }
        // Wake the accept loop so it sees `stop`.
        let _ = TcpStream::connect_timeout(&self.local_addr, Duration::from_millis(100));
    }
}

fn ack_inner(
    h: &Arc<Hub>,
    client: u64,
    client_name: &str,
    id: u32,
    cmd: &Command,
    ok: bool,
    message: &str,
) {
    let t = wall_time();
    let ack: Frame = encode(&Msg::Ack(CommandAck {
        t,
        id,
        ok,
        message: message.into(),
    }))
    .into();
    let text = format!(
        "{} {} from {}: {}",
        cmd.name(),
        if ok { "ACCEPTED" } else { "REJECTED" },
        client_name,
        message
    );
    eprintln!("[pitwall] command {text}  ({cmd:?})");
    let ev: Frame = encode(&Msg::Event(Event {
        t,
        car: "ego".into(),
        kind: "command".into(),
        text,
        value: None,
    }))
    .into();
    for c in h.clients.lock().unwrap().iter() {
        if c.id == client {
            c.push_queue(ack.clone());
        }
        c.push_queue(ev.clone());
    }
    if let Some(tx) = &h.rec {
        for f in [ev, ack] {
            if tx.try_send(f).is_err() {
                h.rec_dropped.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}

fn refuse(mut s: TcpStream, reason: &str, car: &str) {
    let hello = ServerHello {
        version: PROTOCOL_VERSION,
        accepted: false,
        reason: reason.into(),
        car: car.into(),
        server_t: wall_time(),
        ..Default::default()
    };
    let _ = s.write_all(&encode(&Msg::Hello(hello)));
    let _ = s.shutdown(Shutdown::Both);
}

fn handle_client(h: Arc<Hub>, s: TcpStream) {
    lower_priority();
    let peer = s.peer_addr().map(|a| a.to_string()).unwrap_or_default();
    let _ = s.set_nodelay(true);
    set_sndbuf(&s, h.cfg.sndbuf);
    let _ = s.set_write_timeout(Some(h.cfg.write_timeout));
    let _ = s.set_read_timeout(Some(Duration::from_secs(5)));
    let mut rd = match s.try_clone() {
        Ok(r) => r,
        Err(_) => return,
    };
    let hello: ClientHello = match read_frame::<_, ClientMsg>(&mut rd) {
        Ok(Some(ClientMsg::Hello(hl))) => hl,
        _ => return refuse(s, "expected a hello", &h.cfg.car),
    };
    if hello.version != PROTOCOL_VERSION {
        let r = format!(
            "protocol version {} (car speaks {PROTOCOL_VERSION})",
            hello.version
        );
        eprintln!("[pitwall] refused {peer}: {r}");
        return refuse(s, &r, &h.cfg.car);
    }
    let authenticated = !h.cfg.token.is_empty() && hello.token == h.cfg.token;
    if h.cfg.telemetry_needs_token && !authenticated {
        eprintln!("[pitwall] refused {peer}: bad token");
        return refuse(s, "token required", &h.cfg.car);
    }
    if h.clients.lock().unwrap().len() >= h.cfg.max_clients {
        return refuse(s, "too many viewers", &h.cfg.car);
    }
    let id = h.next_id.fetch_add(1, Ordering::Relaxed);
    let name = format!(
        "{}@{peer}",
        if hello.client.is_empty() {
            "viewer"
        } else {
            &hello.client
        }
    );
    let reply = ServerHello {
        version: PROTOCOL_VERSION,
        accepted: true,
        reason: String::new(),
        car: h.cfg.car.clone(),
        commands: h.cfg.allow_commands.clone(),
        authenticated,
        server_t: wall_time(),
    };
    let client = Arc::new(Client {
        id,
        name: name.clone(),
        authenticated,
        out: Mutex::new(Out {
            latest: BTreeMap::new(),
            queue: VecDeque::new(),
            closed: false,
        }),
        cv: Condvar::new(),
        sent: AtomicU64::new(0),
        dropped: AtomicU64::new(0),
        bytes: AtomicU64::new(0),
        acked: AtomicU64::new(0),
    });
    client.push_queue(encode(&Msg::Hello(reply)).into());
    for (k, f) in h.statics.lock().unwrap().iter() {
        client.push_latest(k.clone(), f.clone());
    }
    h.clients.lock().unwrap().push(client.clone());
    eprintln!(
        "[pitwall] viewer connected: {name} (commands {})",
        if authenticated {
            "authenticated"
        } else {
            "not authenticated"
        }
    );

    let wc = client.clone();
    let window = h.cfg.window;
    let writer = std::thread::Builder::new()
        .name("pitwall-write".into())
        .spawn(move || {
            lower_priority();
            writer_loop(&wc, s, window);
            wc.close();
        });
    let _ = rd.set_read_timeout(None);
    loop {
        match read_frame::<_, ClientMsg>(&mut rd) {
            Ok(Some(ClientMsg::Ping(p))) => {
                client.push_queue(
                    encode(&Msg::Pong(Pong {
                        client_t: p.client_t,
                        server_t: wall_time(),
                    }))
                    .into(),
                );
            }
            Ok(Some(ClientMsg::Command(req))) => {
                let name_ok = h.cfg.allow_commands.iter().any(|c| c == req.cmd.name());
                let reject = if !client.authenticated {
                    Some(if h.cfg.token.is_empty() {
                        "commands need a token; none is configured on the car".to_string()
                    } else {
                        "not authenticated (wrong or missing token)".to_string()
                    })
                } else if !name_ok {
                    Some(format!(
                        "command '{}' is not enabled on the car (allow_commands)",
                        req.cmd.name()
                    ))
                } else {
                    None
                };
                match reject {
                    Some(r) => ack_inner(&h, id, &name, req.id, &req.cmd, false, &r),
                    None => {
                        let ci = CommandIn {
                            client: id,
                            client_name: name.clone(),
                            id: req.id,
                            cmd: req.cmd.clone(),
                        };
                        if h.cmd_tx.try_send(ci).is_err() {
                            ack_inner(
                                &h,
                                id,
                                &name,
                                req.id,
                                &req.cmd,
                                false,
                                "car busy, try again",
                            );
                        }
                    }
                }
            }
            Ok(Some(ClientMsg::Credit(b))) => {
                client.acked.fetch_max(b, Ordering::Relaxed);
                let _g = client.out.lock().unwrap();
                client.cv.notify_one();
            }
            Ok(Some(ClientMsg::Hello(_))) => {}
            Ok(None) | Err(_) => break,
        }
        if client.out.lock().unwrap().closed {
            break;
        }
    }
    client.close();
    if let Ok(w) = writer {
        let _ = w.join();
    }
    h.clients.lock().unwrap().retain(|c| c.id != id);
    eprintln!(
        "[pitwall] viewer disconnected: {name} (sent {}, dropped {})",
        client.sent.load(Ordering::Relaxed),
        client.dropped.load(Ordering::Relaxed)
    );
}

fn writer_loop(c: &Client, mut s: TcpStream, window: u64) {
    let mut last_stats = Instant::now();
    let mut bytes_since = 0u64;
    loop {
        let (queue, latest) = {
            let mut o = c.out.lock().unwrap();
            // Wait for credit: at most `window` unacknowledged bytes in flight. Meanwhile
            // new frames replace older ones in the slots.
            while !o.closed
                && c.bytes
                    .load(Ordering::Relaxed)
                    .saturating_sub(c.acked.load(Ordering::Relaxed))
                    > window
            {
                let (g, _) = c.cv.wait_timeout(o, Duration::from_millis(100)).unwrap();
                o = g;
                if last_stats.elapsed() > Duration::from_secs(10) {
                    break; // no credit for 10 s: send stats anyway, the write timeout decides
                }
            }
            while o.queue.is_empty() && o.latest.is_empty() && !o.closed {
                let (g, to) = c.cv.wait_timeout(o, Duration::from_millis(500)).unwrap();
                o = g;
                if to.timed_out() {
                    break;
                }
            }
            if o.closed {
                break;
            }
            (std::mem::take(&mut o.queue), std::mem::take(&mut o.latest))
        };
        let mut buf = Vec::new();
        let mut n = 0u64;
        for f in queue.iter().chain(latest.values()) {
            buf.extend_from_slice(f);
            n += 1;
        }
        if last_stats.elapsed() >= Duration::from_secs(1) {
            let dt = last_stats.elapsed().as_secs_f64();
            let st = LinkStats {
                t: wall_time(),
                sent: c.sent.load(Ordering::Relaxed),
                dropped: c.dropped.load(Ordering::Relaxed),
                bytes_per_s: bytes_since as f64 / dt,
                clients: 0,
            };
            buf.extend_from_slice(&encode(&Msg::Stats(st)));
            last_stats = Instant::now();
            bytes_since = 0;
        }
        if buf.is_empty() {
            continue;
        }
        if s.write_all(&buf).is_err() {
            break;
        }
        bytes_since += buf.len() as u64;
        c.bytes.fetch_add(buf.len() as u64, Ordering::Relaxed);
        c.sent.fetch_add(n, Ordering::Relaxed);
    }
    let _ = s.shutdown(Shutdown::Both);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{read_frame_n, CarState, ClientHello, CommandReq, Event, Meta};
    use std::net::TcpStream;

    fn hello(token: &str) -> ClientMsg {
        ClientMsg::Hello(ClientHello {
            version: PROTOCOL_VERSION,
            client: "test".into(),
            token: token.into(),
        })
    }

    fn connect(addr: std::net::SocketAddr, token: &str) -> TcpStream {
        let mut s = TcpStream::connect(addr).unwrap();
        s.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
        crate::write_frame(&mut s, &hello(token)).unwrap();
        s
    }

    fn next(s: &mut TcpStream) -> Msg {
        loop {
            let m: Msg = read_frame(s).unwrap().unwrap();
            if !matches!(m, Msg::Stats(_)) {
                return m;
            }
        }
    }

    fn wait_clients(srv: &Server, n: usize) {
        for _ in 0..200 {
            if srv.stats().clients == n {
                return;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        panic!("clients {} != {n}", srv.stats().clients);
    }

    #[test]
    fn statics_on_connect_rate_limit_and_reconnect() {
        let cfg = ServerConfig {
            bind: "127.0.0.1:0".into(),
            ..Default::default()
        };
        let (srv, _cmds) = Server::start(cfg).unwrap();
        srv.publish(&Msg::Meta(Meta {
            source: "ros".into(),
            ..Default::default()
        }));
        let car = |t: f64| {
            Msg::Car(CarState {
                t,
                car: "ego".into(),
                ..Default::default()
            })
        };
        assert!(srv.publish(&car(0.0)));
        assert!(
            !srv.publish(&car(0.001)),
            "second car frame within 20 ms is rate-limited"
        );
        for round in 0..2 {
            let mut s = connect(srv.local_addr, "");
            assert!(matches!(next(&mut s), Msg::Hello(h) if h.accepted && !h.authenticated));
            assert!(matches!(next(&mut s), Msg::Meta(_)), "round {round}");
            wait_clients(&srv, 1);
            std::thread::sleep(Duration::from_millis(25));
            srv.publish(&car(1.0));
            assert!(matches!(next(&mut s), Msg::Car(c) if c.t == 1.0));
            drop(s);
            wait_clients(&srv, 0);
        }
    }

    #[test]
    fn latest_wins_drops_instead_of_queueing() {
        let cfg = ServerConfig {
            bind: "127.0.0.1:0".into(),
            rates: Rates {
                car: 1e9,
                ..Default::default()
            },
            sndbuf: 4096,
            ..Default::default()
        };
        let (srv, _cmds) = Server::start(cfg).unwrap();
        let mut s = connect(srv.local_addr, "");
        let (hello, mut read) = read_frame_n::<_, Msg>(&mut s).unwrap().unwrap();
        assert!(matches!(hello, Msg::Hello(_)));
        wait_clients(&srv, 1);
        // The client reads nothing yet: the credit window fills, then frames replace each
        // other in the slot instead of queueing anywhere.
        let big = "x".repeat(2000);
        for k in 0..5000 {
            srv.publish(&Msg::Car(CarState {
                t: k as f64,
                car: big.clone(),
                ..Default::default()
            }));
        }
        std::thread::sleep(Duration::from_millis(100));
        let st = srv.stats();
        assert!(st.per_client[0].2 > 4000, "dropped {:?}", st.per_client);
        // Reading (and crediting) now ends in the newest frame after only a few frames.
        let mut got = 0;
        let mut last_t = 0.0;
        s.set_read_timeout(Some(Duration::from_millis(300)))
            .unwrap();
        while let Ok(Some((m, n))) = read_frame_n::<_, Msg>(&mut s) {
            read += n;
            crate::write_frame(&mut s, &ClientMsg::Credit(read as u64)).unwrap();
            if let Msg::Car(c) = m {
                got += 1;
                last_t = c.t;
            }
        }
        assert_eq!(last_t, 4999.0);
        assert!(got < 30, "got {got}");
    }

    #[test]
    fn commands_need_token_and_allowlist() {
        let cfg = ServerConfig {
            bind: "127.0.0.1:0".into(),
            token: "secret".into(),
            allow_commands: vec!["initial_pose".into()],
            ..Default::default()
        };
        let (srv, cmds) = Server::start(cfg).unwrap();
        let cmd = |id| {
            ClientMsg::Command(CommandReq {
                id,
                cmd: Command::SetInitialPose {
                    x: 1.0,
                    y: 2.0,
                    yaw: 0.5,
                    cov: [0.25, 0.25, 0.07],
                },
            })
        };
        // Wrong token: refused by the server itself, nothing reaches the owner.
        let mut bad = connect(srv.local_addr, "nope");
        assert!(matches!(next(&mut bad), Msg::Hello(h) if h.accepted && !h.authenticated));
        crate::write_frame(&mut bad, &cmd(1)).unwrap();
        let mut acked = false;
        for _ in 0..5 {
            match next(&mut bad) {
                Msg::Ack(a) => {
                    assert!(!a.ok && a.id == 1 && a.message.contains("token"));
                    acked = true;
                    break;
                }
                Msg::Event(Event { kind, .. }) => assert_eq!(kind, "command"),
                _ => {}
            }
        }
        assert!(acked);
        assert!(cmds.recv_timeout(Duration::from_millis(100)).is_err());
        // Right token: handed to the owner, who answers.
        let mut good = connect(srv.local_addr, "secret");
        assert!(matches!(next(&mut good), Msg::Hello(h) if h.authenticated));
        crate::write_frame(&mut good, &cmd(2)).unwrap();
        let ci = cmds.recv_timeout(Duration::from_secs(2)).unwrap();
        assert_eq!(ci.id, 2);
        srv.ack(&ci, true, "published");
        let mut ok = false;
        for _ in 0..5 {
            if let Msg::Ack(a) = next(&mut good) {
                ok = a.ok && a.id == 2;
                break;
            }
        }
        assert!(ok);
    }

    #[test]
    fn commands_off_by_default_even_with_the_token() {
        let cfg = ServerConfig {
            bind: "127.0.0.1:0".into(),
            token: "secret".into(),
            ..Default::default()
        };
        let (srv, cmds) = Server::start(cfg).unwrap();
        let mut s = connect(srv.local_addr, "secret");
        assert!(matches!(next(&mut s), Msg::Hello(h) if h.authenticated && h.commands.is_empty()));
        let req = ClientMsg::Command(CommandReq {
            id: 9,
            cmd: Command::SetInitialPose {
                x: 0.0,
                y: 0.0,
                yaw: 0.0,
                cov: [0.1; 3],
            },
        });
        crate::write_frame(&mut s, &req).unwrap();
        loop {
            if let Msg::Ack(a) = next(&mut s) {
                assert!(
                    !a.ok && a.id == 9 && a.message.contains("not enabled"),
                    "{a:?}"
                );
                break;
            }
        }
        assert!(cmds.recv_timeout(Duration::from_millis(100)).is_err());
    }

    #[test]
    fn telemetry_token_and_version_refusal() {
        let cfg = ServerConfig {
            bind: "127.0.0.1:0".into(),
            token: "t".into(),
            telemetry_needs_token: true,
            ..Default::default()
        };
        let (srv, _c) = Server::start(cfg).unwrap();
        let mut s = connect(srv.local_addr, "x");
        assert!(matches!(next(&mut s), Msg::Hello(h) if !h.accepted && h.reason.contains("token")));
        let mut s = TcpStream::connect(srv.local_addr).unwrap();
        s.set_read_timeout(Some(Duration::from_secs(3))).unwrap();
        crate::write_frame(
            &mut s,
            &ClientMsg::Hello(ClientHello {
                version: 999,
                ..Default::default()
            }),
        )
        .unwrap();
        assert!(
            matches!(next(&mut s), Msg::Hello(h) if !h.accepted && h.reason.contains("version"))
        );
    }
}

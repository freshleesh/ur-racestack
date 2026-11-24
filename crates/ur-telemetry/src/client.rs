//! Viewer-side client: connects to the car, reconnects forever, pings once a second for the
//! round trip and the car-clock offset, and hands every frame to the caller.

use crate::{
    read_frame_n, wall_time, write_frame, ClientHello, ClientMsg, CommandReq, LinkStats, Msg, Ping,
    ServerHello, PROTOCOL_VERSION,
};
use std::net::{TcpStream, ToSocketAddrs};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

#[derive(Debug, Clone)]
pub struct ClientConfig {
    /// `host:port` of the car (`DEFAULT_PORT` if the port is left out).
    pub addr: String,
    pub name: String,
    pub token: String,
}

#[derive(Debug, Clone, Default)]
pub struct LinkStatus {
    pub addr: String,
    pub connected: bool,
    pub hello: Option<ServerHello>,
    /// Smoothed round trip [s].
    pub rtt: Option<f64>,
    /// Car clock minus local clock [s] (NTP-style from pings).
    pub offset: Option<f64>,
    pub last_rx: Option<Instant>,
    pub rx_bytes: u64,
    /// Received bytes per second over the last second.
    pub rx_rate: f64,
    pub connects: u32,
    pub last_error: String,
    /// The car's view of this link (sent, dropped, bytes/s).
    pub server: Option<LinkStats>,
}

impl LinkStatus {
    /// Car-clock "now" estimated on this machine.
    pub fn car_now(&self) -> Option<f64> {
        self.offset.map(|o| wall_time() + o)
    }

    /// Dropped fraction of frames on the car side since connect.
    pub fn drop_rate(&self) -> Option<f64> {
        self.server
            .as_ref()
            .map(|s| s.dropped as f64 / (s.sent + s.dropped).max(1) as f64)
    }
}

pub struct Client {
    pub rx: Receiver<Msg>,
    tx: Sender<ClientMsg>,
    pub status: Arc<Mutex<LinkStatus>>,
    next_id: u32,
}

impl Client {
    pub fn connect(cfg: ClientConfig) -> Self {
        let addr = if cfg.addr.contains(':') {
            cfg.addr.clone()
        } else {
            format!("{}:{}", cfg.addr, crate::DEFAULT_PORT)
        };
        let status = Arc::new(Mutex::new(LinkStatus {
            addr: addr.clone(),
            ..Default::default()
        }));
        let (msg_tx, rx) = mpsc::channel();
        let (tx, cmd_rx) = mpsc::channel::<ClientMsg>();
        let cmd_rx = Arc::new(Mutex::new(cmd_rx));
        let st = status.clone();
        std::thread::Builder::new()
            .name("pitwall-link".into())
            .spawn(move || loop {
                let err = session(&addr, &cfg, &st, &msg_tx, &cmd_rx);
                {
                    let mut s = st.lock().unwrap();
                    s.connected = false;
                    s.last_error = err;
                }
                std::thread::sleep(Duration::from_secs(1));
            })
            .expect("spawn link thread");
        Self {
            rx,
            tx,
            status,
            next_id: 1,
        }
    }

    /// Sends a command; returns its id (echoed in the ack).
    pub fn command(&mut self, cmd: crate::Command) -> u32 {
        let id = self.next_id;
        self.next_id += 1;
        let _ = self.tx.send(ClientMsg::Command(CommandReq { id, cmd }));
        id
    }
}

/// One connection, until it fails. Returns the reason.
fn session(
    addr: &str,
    cfg: &ClientConfig,
    st: &Arc<Mutex<LinkStatus>>,
    out: &Sender<Msg>,
    cmds: &Arc<Mutex<Receiver<ClientMsg>>>,
) -> String {
    let sa = match addr.to_socket_addrs().map(|mut a| a.next()) {
        Ok(Some(a)) => a,
        _ => return format!("cannot resolve {addr}"),
    };
    let mut s = match TcpStream::connect_timeout(&sa, Duration::from_secs(2)) {
        Ok(s) => s,
        Err(e) => return format!("connect {addr}: {e}"),
    };
    let _ = s.set_nodelay(true);
    let _ = s.set_read_timeout(Some(Duration::from_secs(5)));
    let hello = ClientMsg::Hello(ClientHello {
        version: PROTOCOL_VERSION,
        client: cfg.name.clone(),
        token: cfg.token.clone(),
    });
    if let Err(e) = write_frame(&mut s, &hello) {
        return format!("hello: {e}");
    }
    let (h, hello_n) = match read_frame_n::<_, Msg>(&mut s) {
        Ok(Some((Msg::Hello(h), n))) => (h, n as u64),
        Ok(_) => return "no hello from the car".into(),
        Err(e) => return format!("hello: {e}"),
    };
    if !h.accepted {
        st.lock().unwrap().hello = Some(h.clone());
        return format!("refused by the car: {}", h.reason);
    }
    {
        let mut g = st.lock().unwrap();
        g.connected = true;
        g.connects += 1;
        g.hello = Some(h.clone());
        g.last_error.clear();
        // First offset guess from the hello; pings refine it.
        g.offset = Some(h.server_t - wall_time());
        g.rtt = None;
    }
    let _ = out.send(Msg::Hello(h));
    // The car sends stats every second; 5 s of silence means the link is gone.
    let _ = s.set_read_timeout(Some(Duration::from_secs(5)));
    let alive = Arc::new(AtomicBool::new(true));
    let mut ws = match s.try_clone() {
        Ok(w) => w,
        Err(e) => return e.to_string(),
    };
    let _ = ws.set_write_timeout(Some(Duration::from_secs(3)));
    let (a2, cmds2) = (alive.clone(), cmds.clone());
    let read_bytes = Arc::new(std::sync::atomic::AtomicU64::new(hello_n));
    let rb2 = read_bytes.clone();
    let writer = std::thread::spawn(move || {
        let rx = cmds2.lock().unwrap();
        let mut last_ping = Instant::now() - Duration::from_secs(2);
        let mut credited = 0u64;
        while a2.load(Ordering::Relaxed) {
            if last_ping.elapsed() >= Duration::from_secs(1) {
                if write_frame(
                    &mut ws,
                    &ClientMsg::Ping(Ping {
                        client_t: wall_time(),
                    }),
                )
                .is_err()
                {
                    break;
                }
                last_ping = Instant::now();
            }
            // Credit: report what has been read (every 20 ms at most).
            let rb = rb2.load(Ordering::Relaxed);
            if rb != credited {
                if write_frame(&mut ws, &ClientMsg::Credit(rb)).is_err() {
                    break;
                }
                credited = rb;
            }
            match rx.recv_timeout(Duration::from_millis(20)) {
                Ok(m) => {
                    if write_frame(&mut ws, &m).is_err() {
                        break;
                    }
                }
                Err(mpsc::RecvTimeoutError::Timeout) => {}
                Err(mpsc::RecvTimeoutError::Disconnected) => break,
            }
        }
        a2.store(false, Ordering::Relaxed);
        let _ = ws.shutdown(std::net::Shutdown::Both);
    });
    let mut rate_t = Instant::now();
    let mut rate_bytes = 0u64;
    let reason = loop {
        let (m, size) = match read_frame_n::<_, Msg>(&mut s) {
            Ok(Some(m)) => m,
            Ok(None) => break "car closed the connection".to_string(),
            Err(e) => break format!("link lost: {e}"),
        };
        let size = size as u64;
        read_bytes.fetch_add(size, Ordering::Relaxed);
        let mut g = st.lock().unwrap();
        g.last_rx = Some(Instant::now());
        g.rx_bytes += size;
        rate_bytes += size;
        if rate_t.elapsed() >= Duration::from_secs(1) {
            g.rx_rate = rate_bytes as f64 / rate_t.elapsed().as_secs_f64();
            rate_t = Instant::now();
            rate_bytes = 0;
        }
        match m {
            Msg::Pong(p) => {
                let now = wall_time();
                let rtt = (now - p.client_t).max(0.0);
                let off = p.server_t - (p.client_t + rtt / 2.0);
                g.rtt = Some(g.rtt.map_or(rtt, |r| 0.7 * r + 0.3 * rtt));
                g.offset = Some(match g.offset {
                    Some(o) if g.connects > 0 && (o - off).abs() < 0.5 => 0.8 * o + 0.2 * off,
                    _ => off,
                });
            }
            Msg::Stats(sx) => g.server = Some(sx),
            other => {
                drop(g);
                if out.send(other).is_err() {
                    break "viewer closed".into();
                }
            }
        }
    };
    alive.store(false, Ordering::Relaxed);
    let _ = s.shutdown(std::net::Shutdown::Both);
    let _ = writer.join();
    reason
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::server::{Server, ServerConfig};
    use crate::{CarState, Command};

    #[test]
    fn client_connects_streams_and_reconnects() {
        let cfg = ServerConfig {
            bind: "127.0.0.1:0".into(),
            token: "k".into(),
            allow_commands: vec!["initial_pose".into()],
            ..Default::default()
        };
        let (srv, cmds) = Server::start(cfg).unwrap();
        let port = srv.local_addr.port();
        let mut c = Client::connect(ClientConfig {
            addr: format!("127.0.0.1:{port}"),
            name: "t".into(),
            token: "k".into(),
        });
        let deadline = Instant::now() + Duration::from_secs(5);
        while !c.status.lock().unwrap().connected {
            assert!(Instant::now() < deadline);
            std::thread::sleep(Duration::from_millis(10));
        }
        std::thread::sleep(Duration::from_millis(50));
        srv.publish(&Msg::Car(CarState {
            t: 5.0,
            car: "ego".into(),
            ..Default::default()
        }));
        let mut got = false;
        while let Ok(m) = c.rx.recv_timeout(Duration::from_secs(2)) {
            if matches!(m, Msg::Car(ref k) if k.t == 5.0) {
                got = true;
                break;
            }
        }
        assert!(got);
        let id = c.command(Command::SetInitialPose {
            x: 0.0,
            y: 0.0,
            yaw: 0.0,
            cov: [0.1; 3],
        });
        let ci = cmds.recv_timeout(Duration::from_secs(3)).unwrap();
        assert_eq!(ci.id, id);
        srv.ack(&ci, false, "car moving");
        let mut nack = false;
        while let Ok(m) = c.rx.recv_timeout(Duration::from_secs(2)) {
            if let Msg::Ack(a) = m {
                nack = !a.ok && a.message == "car moving";
                break;
            }
        }
        assert!(nack);
        // Pings came back: offset ~0 on one machine.
        std::thread::sleep(Duration::from_millis(1200));
        let off = c.status.lock().unwrap().offset.unwrap();
        assert!(off.abs() < 0.05, "{off}");
        // Server restarts on the same port: the client reconnects by itself.
        drop(srv);
        std::thread::sleep(Duration::from_millis(300));
        let (srv2, _c2) = Server::start(ServerConfig {
            bind: format!("127.0.0.1:{port}"),
            ..Default::default()
        })
        .unwrap();
        let deadline = Instant::now() + Duration::from_secs(10);
        loop {
            {
                let s = c.status.lock().unwrap();
                if s.connected && s.connects >= 2 {
                    break;
                }
            }
            assert!(Instant::now() < deadline, "no reconnect");
            std::thread::sleep(Duration::from_millis(20));
        }
        drop(srv2);
    }
}

//! Data sources: recordings (loaded at start) and the live TCP link to the car. Both feed
//! the same [`Store`]; the UI reads it at a cursor time.

use crate::store::{Run, Store};
use std::sync::{Arc, Mutex};
use ur_telemetry::client::{Client, ClientConfig, LinkStatus};
use ur_telemetry::{Command, Msg};

pub enum Source {
    Replay,
    Live(Box<Live>),
}

pub struct Live {
    last_flush: std::time::Instant,
    pub client: Client,
    pub status: Arc<Mutex<LinkStatus>>,
    record: Option<ur_telemetry::file::Writer>,
    pub received: u64,
}

impl Live {
    pub fn connect(addr: &str, token: &str, record: Option<&str>) -> Result<Self, String> {
        let client = Client::connect(ClientConfig {
            addr: addr.into(),
            name: format!("ur-pitwall@{}", hostname()),
            token: token.into(),
        });
        let status = client.status.clone();
        let record_w = match record {
            Some(p) => Some(
                ur_telemetry::file::Writer::create(std::path::Path::new(p))
                    .map_err(|e| format!("{p}: {e}"))?,
            ),
            None => None,
        };
        Ok(Self {
            last_flush: std::time::Instant::now(),
            client,
            status,
            record: record_w,
            received: 0,
        })
    }

    pub fn command(&mut self, c: Command) -> u32 {
        self.client.command(c)
    }
}

fn hostname() -> String {
    std::fs::read_to_string("/etc/hostname")
        .map(|s| s.trim().to_string())
        .unwrap_or_else(|_| "laptop".into())
}

impl Source {
    /// Moves new data into the store; returns true if anything changed.
    pub fn pump(&mut self, store: &mut Store) -> bool {
        let Source::Live(l) = self else { return false };
        if store.runs.is_empty() {
            store.runs.push(Run::new("live"));
        }
        let mut changed = false;
        while let Ok(m) = l.client.rx.try_recv() {
            if let Some(w) = l.record.as_mut() {
                if !matches!(m, Msg::Hello(_)) {
                    let _ = w.write(&m);
                }
            }
            store.runs[0].push(m);
            l.received += 1;
            changed = true;
        }
        // Flush the viewer-side recording once a second, not every frame.
        if l.last_flush.elapsed().as_secs_f32() >= 1.0 {
            if let Some(w) = l.record.as_mut() {
                let _ = w.flush();
            }
            l.last_flush = std::time::Instant::now();
        }
        changed
    }

    pub fn is_live(&self) -> bool {
        matches!(self, Source::Live(_))
    }

    pub fn live(&mut self) -> Option<&mut Live> {
        match self {
            Source::Live(l) => Some(l),
            _ => None,
        }
    }

    pub fn status(&self) -> Option<LinkStatus> {
        match self {
            Source::Live(l) => Some(l.status.lock().unwrap().clone()),
            _ => None,
        }
    }
}

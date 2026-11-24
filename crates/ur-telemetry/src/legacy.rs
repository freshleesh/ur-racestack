//! Reader for the JSON-lines files of the first Pitwall version (`{"type":"car",...}` per
//! line), so earlier recordings stay viewable.

use crate::{sector, CarState, Event, Meta, Msg, Obstacles, Sector, StackState, Track};
use serde::Deserialize;
use serde_json::Value;

#[derive(Deserialize, Default)]
#[serde(default)]
struct OldTrack {
    name: String,
    raceline: Vec<[f32; 4]>,
    left: Vec<[f32; 2]>,
    right: Vec<[f32; 2]>,
    length: f32,
    ot_sectors: Vec<[f32; 3]>,
    boxes: Vec<[f32; 5]>,
}

#[derive(Deserialize, Default)]
#[serde(default)]
struct OldStack {
    t: f64,
    car: String,
    state: String,
    local: Vec<[f32; 3]>,
    avoid: Vec<[f32; 2]>,
    recovery: Vec<[f32; 2]>,
    dets: Vec<[f32; 4]>,
    pred: Vec<[f32; 2]>,
    ego_pred: Vec<[f32; 2]>,
}

#[derive(Deserialize, Default)]
#[serde(default)]
struct OldCar {
    t: f64,
    car: String,
    x: f32,
    y: f32,
    yaw: f32,
    vx: f32,
    vy: f32,
    r: f32,
    ax: f32,
    ay: f32,
    steer: f32,
    cmd_steer: f32,
    cmd_speed: f32,
    target_speed: Option<f32>,
    s: f32,
    d: f32,
}

#[derive(Deserialize, Default)]
#[serde(default)]
struct OldEvent {
    t: f64,
    car: String,
    kind: String,
    text: String,
    value: Option<f64>,
}

/// One old line to zero or more messages (a stack line becomes `Stack` + `Obstacles`).
pub fn parse_line(line: &str) -> Vec<Msg> {
    let Ok(v) = serde_json::from_str::<Value>(line.trim()) else {
        return Vec::new();
    };
    let kind = v
        .get("type")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_string();
    match kind.as_str() {
        "meta" => vec![Msg::Meta(Meta {
            source: v.get("source").and_then(Value::as_str).unwrap_or("").into(),
            label: v.get("label").and_then(Value::as_str).unwrap_or("").into(),
            info: v.get("info").map(Value::to_string).unwrap_or_default(),
        })],
        "track" => serde_json::from_value::<OldTrack>(v)
            .map(|t| {
                vec![Msg::Track(Track {
                    name: t.name,
                    raceline: t.raceline,
                    left: t.left,
                    right: t.right,
                    length: t.length,
                    sectors: t
                        .ot_sectors
                        .iter()
                        .map(|s| Sector {
                            s0: s[0],
                            s1: s[1],
                            kind: sector::OVERTAKE,
                            flag: s[2] > 0.5,
                        })
                        .collect(),
                    boxes: t.boxes,
                })]
            })
            .unwrap_or_default(),
        "car" => serde_json::from_value::<OldCar>(v)
            .map(|c| {
                vec![Msg::Car(CarState {
                    t: c.t,
                    car: c.car,
                    x: c.x,
                    y: c.y,
                    yaw: c.yaw,
                    vx: c.vx,
                    vy: c.vy,
                    r: c.r,
                    ax: c.ax,
                    ay: c.ay,
                    steer: c.steer,
                    cmd_steer: c.cmd_steer,
                    cmd_speed: c.cmd_speed,
                    target_speed: c.target_speed.unwrap_or(f32::NAN),
                    s: c.s,
                    d: c.d,
                })]
            })
            .unwrap_or_default(),
        "stack" => serde_json::from_value::<OldStack>(v)
            .map(|s| {
                vec![
                    Msg::Stack(StackState {
                        t: s.t,
                        car: s.car.clone(),
                        state: s.state,
                        local: s.local,
                        avoid: s.avoid,
                        recovery: s.recovery,
                        pred: s.pred,
                        ego_pred: s.ego_pred,
                    }),
                    Msg::Obstacles(Obstacles {
                        t: s.t,
                        car: s.car,
                        dets: s.dets,
                    }),
                ]
            })
            .unwrap_or_default(),
        "event" => serde_json::from_value::<OldEvent>(v)
            .map(|e| {
                vec![Msg::Event(Event {
                    t: e.t,
                    car: e.car,
                    kind: e.kind,
                    text: e.text,
                    value: e.value,
                })]
            })
            .unwrap_or_default(),
        _ => Vec::new(),
    }
}

pub fn parse_lines(text: &str) -> Vec<Msg> {
    text.lines().flat_map(parse_line).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn old_lines() {
        let m = parse_lines(
            "{\"type\":\"car\",\"t\":1,\"car\":\"ego\",\"x\":1,\"y\":2,\"yaw\":0,\"vx\":3,\"vy\":0,\"r\":0,\"ax\":0,\"ay\":0,\"steer\":0,\"cmd_steer\":0,\"cmd_speed\":0,\"target_speed\":null,\"s\":0,\"d\":0}\n\
             {\"type\":\"stack\",\"t\":0,\"car\":\"ego\",\"state\":\"OVERTAKE\",\"dets\":[[1,2,0.5,0]]}\n\
             {\"type\":\"track\",\"name\":\"f\",\"raceline\":[],\"left\":[],\"right\":[],\"length\":80,\"ot_sectors\":[[1,2,1]]}\n",
        );
        assert_eq!(m.len(), 4);
        assert!(matches!(&m[0], Msg::Car(c) if c.target_speed.is_nan() && c.vx == 3.0));
        assert!(matches!(&m[2], Msg::Obstacles(o) if o.dets.len() == 1));
        assert!(matches!(&m[3], Msg::Track(t) if t.sectors.len() == 1 && t.sectors[0].flag));
    }
}

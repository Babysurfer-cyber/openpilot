//! 파이썬 `native_hud.py`가 보내는 운전 정보(JSON).

use core::fmt;

use model::hud::{
    CenterIcon, Cruise, Limit, Mode, Naver, Paint, Record, Remote, Route, RouteBar, Shape, SignalBox,
    SignalBoxes, SlowObject, Tires, TrafficEvent, TrafficLight, Turn, TurnIcon, Wheel,
};
use model::{Hud, UiSnapshot};
use serde_json::Value;

use crate::inputs::Inputs;

/// 받을 수 없는 운전 정보.
#[derive(Debug)]
pub enum HudError {
    Json(serde_json::Error),
    /// 이 이름의 값이 약속한 꼴이 아니다
    Shape(&'static str),
}

impl fmt::Display for HudError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Json(error) => write!(f, "hud: {error}"),
            Self::Shape(name) => write!(f, "hud: {name}"),
        }
    }
}

impl core::error::Error for HudError {}

/// 읽은 운전 정보.
#[derive(Debug, Default)]
pub struct HudReading {
    pub hud: Hud,
    /// 꼴이 달라 빼놓은 항목의 수
    pub refused: usize,
}

/// 모르는 이름은 건너뛰고 없는 이름은 기본값으로 둔다. 꼴이 다른 항목은 그것만 빼고 나머지를 보여준다.
pub fn read(text: &[u8]) -> Result<HudReading, HudError> {
    let value: Value = serde_json::from_slice(text).map_err(HudError::Json)?;
    let object = value.as_object().ok_or(HudError::Shape("hud"))?;
    let mut out = HudReading::default();
    macro_rules! items {
        ($($field:ident),* $(,)?) => {$(
            if let Some(value) = object.get(stringify!($field)) {
                match Read::read(value, stringify!($field)) {
                    Ok(value) => out.hud.$field = value,
                    Err(_) => out.refused += 1,
                }
            }
        )*};
    }
    items! {
        metric, korean, speed_tone, cruise, source, offer, mode, remote, gap, light, apn, wifi, limit, naver,
        overtake, wheel, device, tires, record, route, bar, turn, event, icons, boxes, carrot_cruise, vision_lead,
        second_lead_decides, slow, lane_info, lamps, decel, corners, debug, reverse, online,
    }
    Ok(out)
}

/// JSON 값 하나를 읽는다. `name`은 잘못됐을 때 알릴 이름이다.
trait Read: Sized {
    fn read(value: &Value, name: &'static str) -> Result<Self, HudError>;
}

/// 이름마다 값이 있는 것. 이름은 필드의 이름과 같다.
macro_rules! objects {
    ($($kind:ident { $($field:ident),* $(,)? })*) => {$(
        impl Read for $kind {
            fn read(value: &Value, name: &'static str) -> Result<Self, HudError> {
                let object = value.as_object().ok_or(HudError::Shape(name))?;
                let mut out = Self::default();
                $(if let Some(value) = object.get(stringify!($field)) {
                    out.$field = Read::read(value, stringify!($field))?;
                })*
                Ok(out)
            }
        }
    )*};
}

objects! {
    Cruise { text, pump, hidden, pedal }
    Record { on, fault }
    Mode { kind, text, atc, hidden }
    Remote { battery }
    TrafficLight { red, green, app }
    Limit { camera, value }
    Naver { lamps, time, shade }
    Wheel { on, angle, ready, experimental }
    Tires { place, values, low, door }
    Route { turn, icon, distance, arrival, remaining, bar }
    RouteBar { travelled, parts, marks, label, plain }
    Turn { icon, shown, alpha, distance }
    TrafficEvent { x, y, w, h, color, name, distance, icon }
    SignalBoxes { frame, list }
    SlowObject { distance, left, speed, braking }
}

/// 정해진 말 가운데 하나.
macro_rules! words {
    ($($kind:ident { $($word:literal => $value:ident),* $(,)? })*) => {$(
        impl Read for $kind {
            fn read(value: &Value, name: &'static str) -> Result<Self, HudError> {
                match value.as_str() {
                    $(Some($word) => Ok(Self::$value),)*
                    _ => Err(HudError::Shape(name)),
                }
            }
        }
    )*};
}

words! {
    TurnIcon {
        "turn_l" => TurnL, "turn_r" => TurnR, "lane_change_l" => LaneChangeL, "lane_change_r" => LaneChangeR,
        "roundabout" => Roundabout,
    }
    CenterIcon {
        "steer" => Steer, "inhibit" => Inhibit, "lane_change_l" => LaneChangeL, "lane_change_r" => LaneChangeR,
        "blinker_l" => BlinkerL, "blinker_r" => BlinkerR,
    }
    Paint { "category" => Category, "white" => White, "dark" => Dark }
}

macro_rules! whole_numbers {
    ($($kind:ident)*) => {$(
        impl Read for $kind {
            fn read(value: &Value, name: &'static str) -> Result<Self, HudError> {
                value.as_i64().and_then(|value| value.try_into().ok()).ok_or(HudError::Shape(name))
            }
        }
    )*};
}

whole_numbers! { u8 u32 i32 }

impl Read for f32 {
    fn read(value: &Value, name: &'static str) -> Result<Self, HudError> {
        value
            .as_f64()
            .map(|value| value as f32)
            .filter(|value| value.is_finite())
            .ok_or(HudError::Shape(name))
    }
}

impl Read for bool {
    fn read(value: &Value, name: &'static str) -> Result<Self, HudError> {
        value.as_bool().ok_or(HudError::Shape(name))
    }
}

impl Read for String {
    fn read(value: &Value, name: &'static str) -> Result<Self, HudError> {
        value.as_str().map(Into::into).ok_or(HudError::Shape(name))
    }
}

impl<T: Read> Read for Option<T> {
    fn read(value: &Value, name: &'static str) -> Result<Self, HudError> {
        if value.is_null() { Ok(None) } else { T::read(value, name).map(Some) }
    }
}

impl<T: Read> Read for Vec<T> {
    fn read(value: &Value, name: &'static str) -> Result<Self, HudError> {
        value.as_array().ok_or(HudError::Shape(name))?.iter().map(|value| T::read(value, name)).collect()
    }
}

impl<T: Read, const N: usize> Read for [T; N] {
    fn read(value: &Value, name: &'static str) -> Result<Self, HudError> {
        Vec::read(value, name)?.try_into().map_err(|_| HudError::Shape(name))
    }
}

impl<A: Read, B: Read> Read for (A, B) {
    fn read(value: &Value, name: &'static str) -> Result<Self, HudError> {
        match value.as_array().map(Vec::as_slice) {
            Some([a, b]) => Ok((A::read(a, name)?, B::read(b, name)?)),
            _ => Err(HudError::Shape(name)),
        }
    }
}

impl<A: Read, B: Read, C: Read> Read for (A, B, C) {
    fn read(value: &Value, name: &'static str) -> Result<Self, HudError> {
        match value.as_array().map(Vec::as_slice) {
            Some([a, b, c]) => Ok((A::read(a, name)?, B::read(b, name)?, C::read(c, name)?)),
            _ => Err(HudError::Shape(name)),
        }
    }
}

/// `[왼쪽, 위, 오른쪽, 아래, 빨, 초, 파, 진하기, 선 굵기, 끊어진 선, 이름]`
impl Read for SignalBox {
    fn read(value: &Value, name: &'static str) -> Result<Self, HudError> {
        match value.as_array().map(Vec::as_slice) {
            Some([x0, y0, x1, y1, r, g, b, a, width, dashed, label]) => {
                let length = |value| f32::read(value, name);
                let depth = |value| u8::read(value, name);
                Ok(Self {
                    at: [length(x0)?, length(y0)?, length(x1)?, length(y1)?],
                    color: [depth(r)?, depth(g)?, depth(b)?, depth(a)?],
                    width: length(width)?,
                    dashed: bool::read(dashed, name)?,
                    label: String::read(label, name)?,
                })
            }
            _ => Err(HudError::Shape(name)),
        }
    }
}

/// `[꼴, 색, 선 굵기, 자리…]`
impl Read for Shape {
    fn read(value: &Value, name: &'static str) -> Result<Self, HudError> {
        let Some([shape, paint, stroke, at @ ..]) = value.as_array().map(Vec::as_slice) else {
            return Err(HudError::Shape(name));
        };
        let (paint, stroke) = (Paint::read(paint, name)?, f32::read(stroke, name)?);
        let at = at.iter().map(|value| f32::read(value, name)).collect::<Result<Vec<_>, _>>()?;
        let wrong = |_| HudError::Shape(name);
        Ok(match shape.as_str() {
            Some("polygon") if at.len() >= 6 && at.len() % 2 == 0 => Self::Polygon { paint, stroke, at },
            Some("circle") => Self::Circle { paint, stroke, at: at.try_into().map_err(wrong)? },
            Some("round_rect") => Self::RoundRect { paint, stroke, at: at.try_into().map_err(wrong)? },
            Some("line") => Self::Line { paint, stroke, at: at.try_into().map_err(wrong)? },
            _ => return Err(HudError::Shape(name)),
        })
    }
}

/// 바뀌었을 때만 옮긴다.
pub(crate) fn update(out: &mut UiSnapshot, inputs: &Inputs, now_ns: u64) {
    let Some(input) = &inputs.hud else {
        out.hud = None;
        return;
    };
    let hud = out.hud.get_or_insert_default();
    hud.live = false;
    if *hud != input.hud {
        hud.clone_from(&input.hud);
    }
    hud.live = input.is_live(now_ns);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::HudInput;
    use model::hud::{CenterIcon, Shape, TurnIcon};

    #[test]
    fn a_text_becomes_values() {
        let text = r#"{"speed_tone":2,"cruise":{"text":"90","pump":3,"hidden":false,"pedal":true},"source":["atc","45"],"offer":["RES +","65"],
            "remote":{"battery":null},"apn":3,"limit":{"camera":true,"value":80},"someday":[1,2],
            "overtake":["OVERTAKE",1],"wheel":{"on":true,"angle":-12.5},"device":[["CPU","60 C",false]],
            "turn":{"icon":"lane_change_r","shown":true,"alpha":0.35,"distance":["1.2","km"]},
            "bar":{"travelled":0.25,"parts":[[0.0,0.5,3]],"marks":[0.1],"label":"2km","plain":false},
            "event":{"x":1,"y":2,"w":270,"h":150,"color":[255,149,0],"name":"a","distance":["850","m"],
                "icon":[["polygon","category",0.0,1,2,3,4,5,6],["circle","white",2,50,50,10]]},
            "icons":[["steer",0],["lane_change_l",-400]],
            "boxes":{"frame":7,"list":[[0.1,0.2,0.3,0.4,255,0,0,255,3.0,true,"S1"]]},
            "slow":{"distance":30.5,"left":-0.2,"speed":"12","braking":true},"lamps":[2,0],"decel":360,
            "record":{"on":true,"fault":"full"}}"#;
        let HudReading { hud, refused } = read(text.as_bytes()).unwrap();
        assert_eq!(refused, 0);
        assert_eq!((hud.speed_tone, hud.cruise.text.as_str(), hud.cruise.pedal, hud.apn), (2, "90", true, 3));
        assert_eq!(hud.source, Some(("atc".into(), "45".into())));
        assert_eq!(hud.offer, Some(("RES +".into(), "65".into())));
        assert_eq!(hud.remote.map(|remote| remote.battery), Some(None));
        assert_eq!(hud.turn.as_ref().map(|turn| turn.icon), Some(TurnIcon::LaneChangeR));
        assert_eq!(hud.bar.as_ref().map(|bar| bar.parts.as_slice()), Some([(0.0, 0.5, 3)].as_slice()));
        assert!(matches!(
            hud.event.as_ref().unwrap().icon[..],
            [Shape::Polygon { .. }, Shape::Circle { .. }]
        ));
        assert_eq!(hud.icons, [(CenterIcon::Steer, 0), (CenterIcon::LaneChangeL, -400)]);
        assert_eq!(hud.boxes.as_ref().map(|boxes| (boxes.frame, boxes.list.len())), Some((7, 1)));
        assert_eq!((hud.lamps, hud.decel), ([2, 0], 360.0));
        assert_eq!(hud.record, Record { on: true, fault: "full".into() });
        assert_eq!((hud.naver, hud.live), (None, false));
    }

    #[test]
    fn a_wrong_item_does_not_take_the_others_away() {
        let read_one = |text: &str| read(text.as_bytes()).map(|out| (out.hud.gap, out.hud.apn, out.refused));
        assert_eq!(read_one(r#"{"apn":"no","gap":3}"#).unwrap(), (3, 0, 1));
        assert_eq!(read_one(r#"{"apn":999,"gap":3,"route":[],"cruise":{"pump":"x"}}"#).unwrap(), (3, 0, 3));
        assert!(read_one("").is_err() && read_one("[]").is_err() && read_one(r#"{"gap":3"#).is_err());
    }

    #[test]
    fn old_values_are_not_shown() {
        let (mut out, mut inputs) = (UiSnapshot::default(), Inputs::default());
        update(&mut out, &inputs, 5);
        assert_eq!(out.hud, None);
        inputs.hud = Some(HudInput::waiting());
        update(&mut out, &inputs, 5);
        assert_eq!(out.hud, Some(Hud::waiting()));
        inputs.hud = Some(HudInput { hud: Hud { gap: 3, ..Hud::default() }, received_ns: 1_000_000_000 });
        let mut live_at = |now_ns| {
            update(&mut out, &inputs, now_ns);
            let hud = out.hud.as_ref().unwrap();
            (hud.live, hud.gap)
        };
        assert_eq!([live_at(1_000_000_001), live_at(2_600_000_000)], [(true, 3), (false, 3)]);
    }
}

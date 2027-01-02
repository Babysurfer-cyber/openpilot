//! 이 브랜치가 파이썬에서 정하는 운전 정보. 파이썬 `native_hud.py`가 매 틱 JSON 으로 보낸다.
//!
//! 현재속도와 도로, 앞차, 경고는 메시지에서 바로 읽는다. 여기 있는 것이 늦거나 끊겨도 그것들은 남는다.
//! 이름은 JSON 의 이름과 같고, 없는 것은 기본값이다.

/// 신호와 신호 보조의 색 번호. 0 모름 · 1 빨강 · 2 초록 · 3 노랑
pub type LightColor = u8;

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Hud {
    /// 지금 이어서 받는 중. 끊기면 화면은 이 값들을 그리지 않는다
    pub live: bool,
    pub metric: bool,
    pub korean: bool,
    /// 현재속도. 0 보통 · 1 단속 제한을 넘음 · 2 단속 제한의 110% 이상
    pub speed_tone: u8,
    pub cruise: Cruise,
    /// 설정속도보다 낮은 목표속도를 정한 것과 그 속도
    pub source: Option<(String, String)>,
    /// 모델이 올리자고 하는 설정속도. 받아들이는 단추와 그 속도
    pub offer: Option<(String, String)>,
    pub mode: Mode,
    /// 이어진 블루투스 리모컨
    pub remote: Option<Remote>,
    /// 차간 단계 0 ~ 4
    pub gap: u8,
    pub light: TrafficLight,
    /// 0 없음 · 1 APM · 2 APN · 3 APN(순정 내비에 목적지가 있음)
    pub apn: u8,
    pub wifi: bool,
    pub limit: Limit,
    /// 신호등 신호와 남은 시간
    pub naver: Option<Naver>,
    /// 자동 추월 문구와 색. 0 노랑 · 1 초록 · 2 파랑
    pub overtake: Option<(String, u8)>,
    pub wheel: Wheel,
    /// 이름, 값, 나쁨
    pub device: Vec<(String, String, bool)>,
    pub tires: Option<Tires>,
    /// 화면 녹화. 정말 적고 있는지는 `UiSnapshot::recording`이 안다
    pub record: Record,
    /// 목적지까지의 안내
    pub route: Option<Route>,
    /// 목적지 없이 보이는 앞길 막대
    pub bar: Option<RouteBar>,
    /// 순정 내비의 다음 회전
    pub turn: Option<Turn>,
    pub event: Option<TrafficEvent>,
    pub icons: Vec<(CenterIcon, i32)>,
    pub boxes: Option<SignalBoxes>,
    pub carrot_cruise: bool,
    /// 카메라가 본 앞차까지의 거리
    pub vision_lead: Option<f32>,
    /// 앞앞차 때문에 속도를 정하는 중
    pub second_lead_decides: bool,
    pub slow: Option<SlowObject>,
    /// 설정 `ShowLaneInfo`. 0 끔 · 1 차선 · 2 차선과 도로 경계
    pub lane_info: i32,
    /// 옆 깜빡이. 0 꺼짐 · 1 켜졌지만 지금은 어두움 · 2 밝음
    pub lamps: [u8; 2],
    /// 감속도(m/s²). 감속하지 않으면 0
    pub decel: f32,
    /// 왼쪽 위 · 오른쪽 위 · 왼쪽 아래 · 오른쪽 아래
    pub corners: [String; 4],
    pub debug: String,
    pub reverse: bool,
    /// 사이드바의 연결 표시. 네트워크가 있다
    pub online: bool,
}

impl Hud {
    /// 아직 아무것도 받지 못한 기기의 화면.
    pub fn waiting() -> Self {
        Self { lane_info: 1, ..Self::default() }
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Cruise {
    pub text: String,
    /// 설정속도가 바뀐 순간 커지는 정도
    pub pump: f32,
    pub hidden: bool,
    /// 운전자가 페달로 속도를 정하는 중. 핸들은 보지 않는다
    pub pedal: bool,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Record {
    /// 녹화를 켰다. 첫 장을 적기까지 1 ~ 2초쯤 걸린다
    pub on: bool,
    /// 방금 녹화하지 못한 까닭
    pub fault: String,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Mode {
    /// 1 ECO · 2 SAFE · 3 NORM · 4 FAST · 5 AUTO
    pub kind: i32,
    pub text: String,
    pub atc: bool,
    pub hidden: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Remote {
    pub battery: Option<i32>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TrafficLight {
    pub red: bool,
    pub green: bool,
    /// 내비 앱이 알려 준 신호라 크게 그린다
    pub app: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Limit {
    pub camera: bool,
    /// 0 이면 모름
    pub value: i32,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Naver {
    /// 빨강 · 노랑 · 좌회전 · 직진
    pub lamps: [bool; 4],
    pub time: String,
    pub shade: LightColor,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Wheel {
    /// 조향이나 크루즈가 켜져 있다
    pub on: bool,
    pub angle: f32,
    /// 켤 수 있다
    pub ready: bool,
    pub experimental: bool,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Tires {
    /// 1 위 · 2 아래 · 3 둘 다
    pub place: i32,
    /// 앞 왼쪽 · 앞 오른쪽 · 뒤 왼쪽 · 뒤 오른쪽
    pub values: [String; 4],
    pub low: [bool; 4],
    /// 문이 열려 있고 지금 깜박여 보일 차례다
    pub door: bool,
}

impl Tires {
    /// 오른쪽 아래에 차 그림이 있다.
    pub fn has_car(&self) -> bool {
        matches!(self.place, 2 | 3)
    }
}

/// 숫자와 단위.
pub type Distance = (String, String);

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Route {
    /// `carrotMan.xTurnInfo`. 0 이면 없다
    pub turn: i32,
    /// 깜박이는 중이라 지금은 그림을 끈다
    pub icon: bool,
    pub distance: Option<Distance>,
    pub arrival: String,
    pub remaining: String,
    pub bar: Option<RouteBar>,
}

/// 앞길 막대. 자리는 모두 막대 길이에 대한 0 ~ 1 이다.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RouteBar {
    pub travelled: f32,
    /// 시작, 끝, 1 원활 · 2 서행 · 3 정체
    pub parts: Vec<(f32, f32, u8)>,
    pub marks: Vec<f32>,
    pub label: String,
    /// 소통 정보가 없어 온 거리만 칠한다
    pub plain: bool,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum TurnIcon {
    #[default]
    TurnL,
    TurnR,
    LaneChangeL,
    LaneChangeR,
    Roundabout,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Turn {
    pub icon: TurnIcon,
    pub shown: bool,
    pub alpha: f32,
    pub distance: Distance,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Paint {
    Category,
    White,
    Dark,
}

/// 100 × 100 칸에 그린 그림 한 조각.
#[derive(Clone, Debug, PartialEq)]
pub enum Shape {
    Polygon { paint: Paint, stroke: f32, at: Vec<f32> },
    Circle { paint: Paint, stroke: f32, at: [f32; 3] },
    RoundRect { paint: Paint, stroke: f32, at: [f32; 5] },
    Line { paint: Paint, stroke: f32, at: [f32; 4] },
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct TrafficEvent {
    pub x: f32,
    pub y: f32,
    pub w: f32,
    pub h: f32,
    pub color: [u8; 3],
    pub name: String,
    pub distance: Distance,
    pub icon: Vec<Shape>,
}

/// 화면 가운데 방향 표시.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CenterIcon {
    Steer,
    Inhibit,
    LaneChangeL,
    LaneChangeR,
    BlinkerL,
    BlinkerR,
}

/// 도로 카메라 장면 하나에서 본 신호등들.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SignalBoxes {
    pub frame: u32,
    pub list: Vec<SignalBox>,
}

/// 자리는 장면의 폭과 높이에 대한 0 ~ 1 이다.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SignalBox {
    pub at: [f32; 4],
    pub color: [u8; 4],
    pub width: f32,
    pub dashed: bool,
    pub label: String,
}

/// 레이더만 본 느린 물체.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SlowObject {
    pub distance: f32,
    /// 왼쪽이 양수
    pub left: f32,
    pub speed: String,
    /// 이것 때문에 줄이는 중
    pub braking: bool,
}

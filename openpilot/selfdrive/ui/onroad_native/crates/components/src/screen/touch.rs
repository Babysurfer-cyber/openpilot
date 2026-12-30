//! 손가락이 닿은 자리를 할 일로 바꾼다.
//!
//! 충격 안내가 맨 먼저다. 그다음 C3 는 사이드바와 당근(실험 모드) 버튼을 보고, 남은 곳을 누르면 사이드바를
//! 여닫는다. C4 는 어디를 눌러도 홈으로 간다. 순서와 누르는 때는 기존 UI 와 같다.

use model::hud::Tires;
use model::{Device, ImpactFeedback, UiSnapshot};
use scene::{Point, Rect};

use crate::shell::sidebar::{self, Button};

/// 화면 밖에서 해 줄 일.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Action {
    Settings(Page),
    CarrotWeb,
    /// 실험 모드를 바꾼다. 바꿔도 되는지는 받는 쪽이 정한다
    Experimental,
    /// 기기 상태 줄을 켜거나 끈다
    DeviceInfo,
    /// 운전자 카메라를 미리 본다
    DriverView,
    /// 화면 녹화를 켜거나 끈다
    Record,
    /// 화면이 쓰지 않은 손길이 끝남
    Tapped,
    /// 충격 안내를 띄운 쪽에 줄 답
    Impact(ImpactFeedback),
}

/// 열 설정 화면.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Page {
    Device = 0,
    Toggles = 1,
    Network = 2,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Press {
    Down,
    Move,
    Up,
}

/// 누르기 시작한 곳. 떼는 곳이 달라도 이쪽 일이다.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Grip {
    Sidebar(Option<Button>),
    Mark,
    Road,
    /// 기기 상태 줄
    Info,
    /// 핸들 그림의 둘레. 참이면 그림 위에서 눌렀다
    Wheel(bool),
    /// 오른쪽 아래 차 그림
    Car,
}

/// 기존 화면에서 기기 상태 줄과 핸들 그림이 받는 자리. 오른쪽 끝에서 잰다. `onroad/onroad_touch.py`
const INFO: Rect = Rect::new(280.0, 255.0, 250.0, 550.0);
const WHEEL: Rect = Rect::new(250.0, 0.0, 250.0, 255.0);
/// 차 그림과 타이어 숫자. 높이도 화면 아래 끝에서 잰다
const CAR: Rect = Rect::new(250.0, 250.0, 250.0, 250.0);
/// 핸들 그림
const WHEEL_AT: Point = Point::new(150.0, 139.0);
const WHEEL_RADIUS: f32 = 96.0;
/// 출발하거나 화면을 누르면 사이드바가 이만큼 열려 있다(초). `layouts/main.py`
const SIDEBAR_SHOW: f64 = 5.0;

#[derive(Debug, Default)]
pub(super) struct Touch {
    grip: Option<Grip>,
    pub sidebar_open: bool,
    /// 이때 사이드바를 닫는다
    closes_at: Option<f64>,
    started: bool,
}

/// C3 의 당근 자리. 화면(가로) px 이다.
#[derive(Clone, Copy, Debug)]
pub(super) struct Mark {
    pub center: Point,
    pub radius: f32,
}

impl Mark {
    fn has(&self, at: Point) -> bool {
        (at - self.center).length() <= self.radius
    }
}

impl Touch {
    /// 새로 출발하면 사이드바를 닫고 도로만 보여준다. 이 브랜치의 화면은 잠깐 열었다가 닫는다. `layouts/main.py`
    pub fn watch(&mut self, now: &UiSnapshot) {
        if now.drive.started && !self.started {
            self.sidebar_open = now.hud.is_some();
            self.closes_at = None;
        }
        self.started = now.drive.started;
    }

    /// 열어 둔 시간이 지나면 닫는다. 그리는 동안 매 화면 부른다.
    pub fn expire(&mut self, now: &UiSnapshot, time: f64) {
        if now.hud.is_none() || !self.sidebar_open {
            self.closes_at = None;
        } else if time >= *self.closes_at.get_or_insert(time + SIDEBAR_SHOW) {
            (self.sidebar_open, self.closes_at) = (false, None);
        }
    }

    /// 이 브랜치의 화면에서 도로 말고 다른 일을 하는 자리.
    fn corner(&self, now: &UiSnapshot, (width, height): (f32, f32), at: Point) -> Option<Grip> {
        let hud = now.hud.as_ref()?;
        let from_right = |r: Rect| {
            let left = width - r.x;
            (left..left + r.w).contains(&at.x) && (r.y..r.bottom()).contains(&at.y)
        };
        if from_right(INFO) {
            Some(Grip::Info)
        } else if from_right(WHEEL) {
            let on_wheel = (at - Point::new(width - WHEEL_AT.x, WHEEL_AT.y)).length() <= WHEEL_RADIUS;
            Some(Grip::Wheel(on_wheel))
        } else if hud.tires.as_ref().is_some_and(Tires::has_car)
            && from_right(Rect::new(CAR.x, height - CAR.y, CAR.w, CAR.h))
        {
            Some(Grip::Car)
        } else {
            None
        }
    }

    /// 지금 누르고 있는 사이드바 버튼.
    pub fn pressed(&self) -> Option<Button> {
        match self.grip {
            Some(Grip::Sidebar(button)) => button,
            _ => None,
        }
    }

    pub fn follow(
        &mut self,
        now: &UiSnapshot,
        device: Device,
        mark: Option<Mark>,
        press: Press,
        at: Point,
    ) -> Option<Action> {
        self.watch(now);
        let on_mark = now.hud.is_none() && mark.is_some_and(|mark| mark.has(at));
        let corner = self.corner(now, crate::size(device), at);
        let status = &now.shell.sidebar;
        match (press, self.grip) {
            (Press::Down, _) => {
                let in_sidebar = self.sidebar_open && at.x < sidebar::WIDTH;
                self.grip = Some(match device {
                    Device::C3 if in_sidebar => Grip::Sidebar(sidebar::hit(status, at)),
                    Device::C3 if on_mark => Grip::Mark,
                    Device::C3 => corner.unwrap_or(Grip::Road),
                    Device::C4 => Grip::Road,
                });
                if device == Device::C3 && self.grip == Some(Grip::Road) {
                    (self.sidebar_open, self.closes_at) = (!self.sidebar_open, None);
                }
                None
            }
            (Press::Move, Some(Grip::Sidebar(_))) => {
                self.grip = Some(Grip::Sidebar(sidebar::hit(status, at)));
                None
            }
            (Press::Move, _) => None,
            (Press::Up, grip) => {
                self.grip = None;
                match grip? {
                    Grip::Sidebar(_) => self.button(sidebar::hit(status, at)?),
                    Grip::Mark => on_mark.then_some(Action::Experimental),
                    Grip::Road => Some(Action::Tapped),
                    Grip::Info => (corner == Some(Grip::Info)).then_some(Action::DeviceInfo),
                    Grip::Car => (corner == Some(Grip::Car)).then_some(Action::Record),
                    Grip::Wheel(pressed) => {
                        (pressed && corner == Some(Grip::Wheel(true))).then_some(Action::DriverView)
                    }
                }
            }
        }
    }

    fn button(&mut self, button: Button) -> Option<Action> {
        Some(match button {
            Button::CarrotWeb => Action::CarrotWeb,
            Button::Settings | Button::Microphone | Button::Connection => {
                self.sidebar_open = false;
                Action::Settings(match button {
                    Button::Microphone => Page::Toggles,
                    Button::Connection => Page::Network,
                    _ => Page::Device,
                })
            }
        })
    }

    /// 손을 떼는 것을 보지 못했을 때.
    pub fn forget(&mut self) {
        self.grip = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const MARK: Mark = Mark { center: Point::new(2000.0, 100.0), radius: 80.0 };
    const ROAD: Point = Point::new(1200.0, 600.0);
    const SETTINGS: Point = Point::new(100.0, 90.0);
    const WEB: Point = Point::new(150.0, 950.0);

    fn tap(touch: &mut Touch, device: Device, from: Point, to: Point) -> Option<Action> {
        let mut now = UiSnapshot::default();
        now.shell.sidebar.recording_audio = true;
        let mark = (device == Device::C3).then_some(MARK);
        assert_eq!(touch.follow(&now, device, mark, Press::Down, from), None);
        assert_eq!(touch.follow(&now, device, mark, Press::Move, to), None);
        touch.follow(&now, device, mark, Press::Up, to)
    }

    #[test]
    fn tapping_the_road_opens_and_closes_the_sidebar() {
        let mut touch = Touch::default();
        // 닫혀 있으면 왼쪽도 도로다.
        assert_eq!(tap(&mut touch, Device::C3, SETTINGS, SETTINGS), Some(Action::Tapped));
        assert!(touch.sidebar_open);
        tap(&mut touch, Device::C3, ROAD, ROAD);
        assert!(!touch.sidebar_open);
    }

    #[test]
    fn a_new_drive_starts_with_the_sidebar_closed() {
        let mut touch = Touch::default();
        let mut now = UiSnapshot::default();
        now.drive.started = true;
        touch.watch(&now);
        touch.follow(&now, Device::C3, None, Press::Down, ROAD);
        touch.follow(&now, Device::C3, None, Press::Up, ROAD);
        touch.watch(&now);
        assert!(touch.sidebar_open);
        touch.watch(&UiSnapshot::default());
        touch.watch(&now);
        assert!(!touch.sidebar_open);
    }

    #[test]
    fn a_button_acts_where_the_finger_leaves() {
        let mut touch = Touch { sidebar_open: true, ..Touch::default() };
        assert_eq!(tap(&mut touch, Device::C3, SETTINGS, ROAD), None);
        assert_eq!(tap(&mut touch, Device::C3, SETTINGS, WEB), Some(Action::CarrotWeb));
        assert!(touch.sidebar_open, "웹은 위에 겹쳐 뜬다");
        let settings = Some(Action::Settings(Page::Device));
        assert_eq!(tap(&mut touch, Device::C3, SETTINGS, SETTINGS), settings);
        assert!(!touch.sidebar_open);
    }

    #[test]
    fn the_carrot_changes_the_mode_and_leaves_the_sidebar_alone() {
        let mut touch = Touch::default();
        assert_eq!(tap(&mut touch, Device::C3, MARK.center, MARK.center), Some(Action::Experimental));
        assert_eq!(tap(&mut touch, Device::C3, MARK.center, ROAD), None);
        assert!(!touch.sidebar_open);
    }

    #[test]
    fn a_small_screen_only_reports_the_tap() {
        let mut touch = Touch::default();
        let at = Point::new(100.0, 90.0);
        assert_eq!(tap(&mut touch, Device::C4, at, at), Some(Action::Tapped));
        assert!(!touch.sidebar_open);
        // 화면을 쥐기 전에 누른 손가락을 떼도 아무 일이 없다.
        let up = touch.follow(&UiSnapshot::default(), Device::C4, None, Press::Up, at);
        assert_eq!(up, None);
    }

    /// 이 브랜치의 화면.
    fn ours() -> UiSnapshot {
        let mut now = UiSnapshot { hud: Some(model::Hud::default()), ..UiSnapshot::default() };
        now.drive.started = true;
        now
    }

    #[test]
    fn the_sidebar_closes_by_itself() {
        let (mut touch, now) = (Touch::default(), ours());
        touch.watch(&now);
        let open_at = |touch: &mut Touch, time| {
            touch.expire(&now, time);
            touch.sidebar_open
        };
        assert!(open_at(&mut touch, 10.0) && open_at(&mut touch, 14.9), "출발하면 잠깐 열려 있다");
        assert!(!open_at(&mut touch, 15.1) && !open_at(&mut touch, 100.0));
        touch.follow(&now, Device::C3, None, Press::Down, ROAD);
        assert_eq!(touch.follow(&now, Device::C3, None, Press::Up, ROAD), Some(Action::Tapped));
        assert!(open_at(&mut touch, 100.0) && open_at(&mut touch, 104.9) && !open_at(&mut touch, 105.1));
    }

    #[test]
    fn the_right_side_has_its_own_buttons() {
        let (mut touch, now) = (Touch::default(), ours());
        touch.watch(&now);
        touch.sidebar_open = false;
        let mut tap = |from: Point, to: Point| {
            touch.follow(&now, Device::C3, Some(MARK), Press::Down, from);
            touch.follow(&now, Device::C3, Some(MARK), Press::Up, to)
        };
        let (info, wheel) = (Point::new(2000.0, 500.0), Point::new(2010.0, 139.0));
        assert_eq!(tap(info, info), Some(Action::DeviceInfo));
        assert_eq!(tap(info, ROAD), None);
        assert_eq!(tap(wheel, wheel), Some(Action::DriverView));
        assert_eq!(
            tap(Point::new(1920.0, 30.0), Point::new(1920.0, 30.0)),
            None,
            "그림 둘레는 아무 일도 하지 않는다"
        );
        assert!(!touch.sidebar_open);
    }

    /// 차 그림을 누르면 녹화다. 그림이 없으면 그 자리도 도로다.
    #[test]
    fn the_car_is_the_record_button() {
        let (mut touch, mut now) = (Touch::default(), ours());
        touch.watch(&now);
        touch.sidebar_open = false;
        let car = Point::new(2035.0, 953.0);
        let mut tap = |now: &UiSnapshot, to: Point| {
            touch.follow(now, Device::C3, Some(MARK), Press::Down, car);
            (touch.follow(now, Device::C3, Some(MARK), Press::Up, to), touch.sidebar_open)
        };
        for place in [2, 3] {
            now.hud.as_mut().unwrap().tires = Some(Tires { place, ..Tires::default() });
            assert_eq!(tap(&now, car), (Some(Action::Record), false));
            assert_eq!(tap(&now, ROAD), (None, false));
        }
        now.hud.as_mut().unwrap().tires = Some(Tires { place: 1, ..Tires::default() });
        assert_eq!(tap(&now, car), (Some(Action::Tapped), true));
    }

    #[test]
    fn the_connection_opens_the_network_page() {
        let mut touch = Touch { sidebar_open: true, ..Touch::default() };
        let at = Point::new(150.0, 700.0);
        assert_eq!(tap(&mut touch, Device::C3, at, at), Some(Action::Settings(Page::Network)));
    }
}

use model::hud::{Distance, Mode, RouteBar, SlowObject, Tires, TrafficLight, Turn, TurnIcon};
use model::{Alert, AlertSize, ControlState, Device, Hud, Point3, UiSnapshot};
use scene::{Item, Scene};

use crate::ui::testing::{fonts, ui};
use crate::{Frame, Layer, Layers, Screen};

fn distance(number: &str) -> Distance {
    (number.into(), "m".into())
}

/// 순정 내비 안내와 막대가 있고 자동 모드로 달리는 화면.
fn driving() -> UiSnapshot {
    let mut now = UiSnapshot::default();
    now.drive.started = true;
    now.car.speed_kph = 98.0;
    now.road.path = (0..33).map(|i| Point3 { x: i as f32 * 3.0, y: 0.0, z: 1.2 }).collect();
    let bar = RouteBar { parts: vec![(0.0, 1.0, 1)], marks: vec![0.1], ..RouteBar::default() };
    let turn = Turn { icon: TurnIcon::LaneChangeR, shown: true, alpha: 1.0, distance: distance("800") };
    now.hud = Some(Hud {
        live: true,
        mode: Mode { kind: 5, text: "AUTO".into(), ..Mode::default() },
        bar: Some(bar),
        turn: Some(turn),
        device: vec![("VOLT".into(), "13.8V".into(), false); 4],
        ..Hud::waiting()
    });
    now
}

/// 나타나는 움직임이 끝난 다음의 화면.
fn compose(now: &UiSnapshot, layers: Layers) -> Scene {
    let (fonts, mut scene) = (fonts(), Scene::default());
    let mut screen = Screen::new(Device::C3, "ko");
    for step in 0..160 {
        let frame = Frame { snapshot: now, time: 1.0 + f64::from(step) * 0.05, video: None, layers };
        screen.compose(frame, &fonts, &mut scene);
    }
    scene
}

/// 그린 것의 수. 빛과 글자를 모두 센다.
fn drawn(now: &UiSnapshot, layers: Layers) -> usize {
    let scene = compose(now, layers);
    scene.glyphs.len() + scene.vertices.len() + scene.icon_parts.len()
}

fn only(layer: Layer) -> Layers {
    Layers::only([layer])
}

fn change(change: impl FnOnce(&mut Hud)) -> UiSnapshot {
    let mut now = driving();
    change(now.hud.as_mut().unwrap());
    now
}

/// 이 브랜치가 쓰지 않는 표시는 값이 있어도 나오지 않는다.
#[test]
fn what_this_branch_removed_stays_off() {
    let now = driving();
    let bare = drawn(&now, Layers::only([]));
    for layer in [
        Layer::Clock,
        Layer::DriverMonitor,
        Layer::DeviceStatus,
        Layer::LaneMode,
        Layer::TurnGuide,
        Layer::CarrotMark,
        Layer::ComputeBadge,
        Layer::JunctionBadge,
    ] {
        assert_eq!(drawn(&now, only(layer)), bare, "{layer:?}");
    }
    assert!(drawn(&now, only(Layer::Hud)) > bare);
}

/// 파이썬 값이 끊기면 오래된 안내를 남기지 않는다. 현재속도와 앞차, 경고는 남는다.
#[test]
fn a_stale_text_leaves_only_the_speed() {
    let live = compose(&driving(), only(Layer::Hud)).glyphs.len();
    let stale = compose(&change(|hud| hud.live = false), only(Layer::Hud)).glyphs.len();
    assert!(live > stale && stale > 0, "{live} {stale}");
}

/// 기존 화면처럼 `ShowLaneInfo`가 차선과 도로 경계를 켜고 끈다.
#[test]
fn the_lane_setting_is_followed() {
    let mut now = driving();
    now.road.lanes = [0, 1, 2, 3].map(|_| now.road.path.clone());
    (now.road.lane_probs, now.road.lane_show) = ([0.9; 4], [1.0; 4]);
    let count = |now: &mut UiSnapshot, lane_info| {
        now.hud.as_mut().unwrap().lane_info = lane_info;
        drawn(now, only(Layer::LaneLine))
    };
    assert!(count(&mut now, 0) < count(&mut now, 1));
    assert_eq!(count(&mut now, 1), count(&mut now, 2));
}

/// 오른쪽 정보는 왼쪽 판만큼 화면 끝에 붙고 넘치지 않는다.
#[test]
fn the_right_side_keeps_its_margin() {
    let now = change(|hud| {
        (hud.turn, hud.bar) = (None, None);
        let values = core::array::from_fn(|_| "36".into());
        hud.tires = Some(Tires { place: 3, values, ..Tires::default() });
    });
    let scene = compose(&now, only(Layer::Hud));
    let farthest = scene.glyphs.iter().map(|glyph| glyph.x).fold(0.0, f32::max);
    // 마지막 숫자의 왼쪽 끝이다. 42 px 숫자 한 자의 폭은 27 px 쯤이다.
    assert!((2105.0..=2120.0).contains(&farthest), "{farthest}");
}

/// 녹화 중이면 차 그림 위에 REC 가 뜨고 다른 글자와 겹치지 않는다.
#[test]
fn recording_is_told_above_the_car() {
    let mut now = change(|hud| {
        let values = core::array::from_fn(|_| "36".into());
        hud.tires = Some(Tires { place: 3, values, ..Tires::default() });
    });
    let quiet = compose(&now, only(Layer::Hud)).glyphs.len();
    now.recording = true;
    let scene = compose(&now, only(Layer::Hud));
    assert_eq!(scene.glyphs.len(), quiet + 3);
    now.hud.as_mut().unwrap().tires.as_mut().unwrap().place = 1;
    let without_car = compose(&now, only(Layer::Hud)).glyphs.len();
    assert_eq!(without_car, quiet - 8, "차 그림이 없으면 표시도 없다");
}

/// 감속해도 길과 차선의 색이 그대로다.
#[test]
fn braking_leaves_the_road_as_it_is() {
    let mut now = driving();
    (now.drive.engaged, now.drive.state) = (true, ControlState::Engaged);
    now.road.lanes = [0, 1, 2, 3].map(|_| now.road.path.clone());
    (now.road.lane_probs, now.road.lane_show) = ([0.9; 4], [1.0; 4]);
    let road = |now: &UiSnapshot| {
        let scene = compose(now, Layers::only([Layer::Path, Layer::LaneLine]));
        format!("{:?}{:?}", scene.vertices, scene.items)
    };
    let calm = road(&now);
    now.car.brake_lights = true;
    assert!(road(&now) == calm);
    // 곧 줄일 속도도 색으로 미리 알리지 않는다.
    now.plan.slowdown_kph = Some(16.0);
    assert!(road(&now) == calm);
    now.hud = None;
    let braking = road(&now);
    now.car.brake_lights = false;
    let slowing = road(&now);
    now.plan.slowdown_kph = None;
    let plain = road(&now);
    assert!(braking != slowing && slowing != plain && plain != braking);
}

/// 모델만 본 차는 내 길에만 표시하고, 레이더가 본 차에는 테두리와 파동을 더한다.
#[test]
fn a_merging_car_is_marked() {
    let mut now = driving();
    let plain = drawn(&now, only(Layer::CutIn));
    let mut with = |lateral| {
        now.road.cut_in = Some(model::CutIn { from_right: true, distance: 30.0, lateral });
        drawn(&now, only(Layer::CutIn))
    };
    let (guessed, seen) = (with(None), with(Some(-2.0)));
    assert!(guessed > plain && seen > guessed + 500, "{plain} {guessed} {seen}");
}

/// 옆 차로의 차는 화면 끝에 걸려도 그 자리에 둔다. 앞차 박스만 화면 안으로 끌어온다.
#[test]
fn the_mark_of_a_close_car_may_leave_the_screen() {
    let mut now = driving();
    let mut left = |lateral| {
        now.road.cut_in = Some(model::CutIn { from_right: false, distance: 7.0, lateral: Some(lateral) });
        let scene = compose(&now, only(Layer::CutIn));
        scene.vertices.iter().map(|vertex| vertex.x).fold(f32::INFINITY, f32::min)
    };
    let (near, far) = (left(2.0), left(3.5));
    assert!(far < near - 200.0 && far < -100.0, "{near} {far}");
}

/// 전체 화면 경고 중에는 파동과 빛이 멈춘다.
#[test]
fn the_mark_stands_still_under_a_full_alert() {
    let mut now = driving();
    now.road.cut_in = Some(model::CutIn { from_right: true, distance: 30.0, lateral: Some(-2.0) });
    let vertices = |now: &UiSnapshot, steps: u32| {
        let (fonts, mut scene) = (fonts(), Scene::default());
        let mut screen = Screen::new(Device::C3, "ko");
        for step in 0..steps {
            let time = 1.0 + f64::from(step) * 0.05;
            screen.compose(
                Frame { snapshot: now, time, video: None, layers: only(Layer::CutIn) },
                &fonts,
                &mut scene,
            );
        }
        scene.vertices
    };
    assert!(vertices(&now, 160) != vertices(&now, 167));
    now.drive.alert = Some(Alert { size: AlertSize::Full, ..Alert::default() });
    assert!(vertices(&now, 160) == vertices(&now, 167));
}

#[test]
fn the_slow_object_is_boxed_on_the_road() {
    let slow = SlowObject { distance: 20.0, left: 0.0, speed: "17".into(), braking: true };
    let with = drawn(&change(|hud| hud.slow = Some(slow)), only(Layer::Hud));
    assert!(with > drawn(&driving(), only(Layer::Hud)));
}

/// 설정속도가 바뀐 순간 두 자리도 세 자리도 같은 비율로 커지고, 옆의 숫자를 덮지 않는다.
#[test]
fn the_set_speed_grows_in_its_place() {
    // 왼쪽 아래 상자의 큰 숫자 둘. (글자 크기, 첫 자리, 끝 자리의 왼쪽)
    let numbers = |text: &str, pump| {
        let now = change(|hud| {
            *hud = Hud { live: true, ..Hud::waiting() };
            (hud.cruise.text, hud.cruise.pump) = (text.into(), pump);
            hud.source = Some(("atc".into(), "100".into()));
        });
        let scene = compose(&now, only(Layer::Hud));
        let number = |item: &Item| {
            let Item::Text(text) = item else { return None };
            let glyphs = &scene.glyphs[text.glyphs.start as usize..text.glyphs.end as usize];
            let (first, last) = (glyphs.first()?, glyphs.last()?);
            (text.size > 50.0 && first.x < 480.0 && first.y > 750.0).then_some((text.size, first.x, last.x))
        };
        let [set, source] = scene.items.iter().filter_map(number).collect::<Vec<_>>()[..] else { panic!() };
        [set, source]
    };
    for text in ["90", "100"] {
        let ([rest, _], [popped, source]) = (numbers(text, 0.0), numbers(text, 5.0));
        assert!((popped.0 / rest.0 - 1.17).abs() < 0.01, "{text}: {rest:?} -> {popped:?}");
        // 숫자는 모두 같은 폭이라 마지막 숫자의 끝은 한 자리 폭 뒤다.
        let digit = (popped.2 - popped.1) / (text.len() - 1) as f32;
        assert!(popped.1 > 20.0 && popped.2 + digit < source.1 + 6.0, "{text}: {popped:?} {source:?}");
    }
}

/// 속도를 줄이는 까닭은 가장 긴 이름도 잘리지 않고 설정속도와 신호등 사이에 들어간다.
#[test]
fn the_reason_of_the_slowdown_is_shown_whole() {
    let name = |text: &str| {
        let now = change(|hud| {
            *hud = Hud { live: true, ..Hud::waiting() };
            hud.source = Some((text.into(), "45".into()));
        });
        let glyphs = compose(&now, only(Layer::Hud)).glyphs;
        let row = |x: f32, y: f32| (285.0..420.0).contains(&x) && (770.0..840.0).contains(&y);
        glyphs.iter().filter(|glyph| row(glyph.x, glyph.y)).map(|glyph| glyph.x).collect::<Vec<_>>()
    };
    for text in [
        "ATC", "ATC2", "ROUTE", "ROAD", "TURN", "BUMP", "SECTION", "POLICE", "WAZE", "RAMP", "VTRUN", "MODEL",
    ] {
        assert_eq!(name(text).len(), text.len(), "{text}: {:?}", name(text));
    }
}

/// 제한속도 표지판에는 숫자만 있고, 단속 중에만 `CAM`이 붙는다.
#[test]
fn the_limit_sign_names_only_a_camera() {
    let letters = |value, camera| {
        let now = change(|hud| {
            *hud = Hud { live: true, ..Hud::waiting() };
            (hud.limit.value, hud.limit.camera) = (value, camera);
        });
        // 옆의 모드와 통신 글자 사이
        let is_sign = |x: f32, y: f32| (162.0..278.0).contains(&x) && y > 900.0;
        compose(&now, only(Layer::Hud)).glyphs.iter().filter(|glyph| is_sign(glyph.x, glyph.y)).count()
    };
    assert_eq!(letters(100, false), 3);
    assert_eq!(letters(50, false), 2);
    assert_eq!(letters(50, true), 2 + "CAM".len());
}

/// 초당 20번 이어지는 신호 판단과 그때마다 등에 보이는 것. 0 없음 · 1 빨강 · 2 초록
fn lit(seen: &str) -> String {
    let (now, fonts, mut signal) = (UiSnapshot::default(), fonts(), super::Signal::default());
    let see = |code| TrafficLight { red: code == '1', green: code == '2', ..TrafficLight::default() };
    let mut shown = |(step, code): (usize, char)| {
        let ui = ui(&now, Device::C3, 1.0 + step as f64 * 0.05, &fonts);
        let light = signal.follow(&ui, see(code)).value;
        if light.red { '1' } else { ['0', '2'][usize::from(light.green)] }
    };
    seen.chars().enumerate().map(&mut shown).collect()
}

/// 신호 판단이 끊기거나 뒤바뀌어도 등은 깜박이지 않는다.
#[test]
fn the_signal_does_not_flicker() {
    // 빨강 사이로 끼는 초록과 빈 칸은 지나친다.
    assert_eq!(lit("11101100222221100011"), "1".repeat(20));
    // 초록은 0.4초 이어지면 켜진다.
    assert_eq!(lit("111122222222222"), "111111111111222");
    // 놓친 색은 2초 뒤에 꺼진다.
    let lost = lit(&format!("1{}", "0".repeat(60)));
    assert_eq!(lost.trim_end_matches('0').len(), 1 + 40);
}

/// 빨강은 한 번만 보여도 차가 멈추기 시작하므로 등이 늦지 않는다.
#[test]
fn a_red_signal_is_never_late() {
    assert_eq!(lit("0001000"), "0001111");
    assert_eq!(lit("2221222"), "2221111");
}

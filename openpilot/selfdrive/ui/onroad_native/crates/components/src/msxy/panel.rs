//! 왼쪽 아래 속도 판과 그 위의 신호 줄. `onroad/hud_renderer.py` `_draw_carrot_speed_panel`

use model::Hud;
use model::hud::{Naver, Remote, TrafficLight};
use scene::{Cap, InkBounds, Painter, Point, Rect, Rgba};

use super::{
    AMBER, BLUE, DARK, DIM, GREEN, INK, LEFT, PANEL_BOTTOM, PANEL_WIDTH, RED, lamp, light_color, plate,
};
use crate::state::DriveState;
use crate::tokens::font::weight;
use crate::tokens::{color, speed_limit, traffic_light};
use crate::{Change, FittedNumber, Look, Phase, Settle, Settled, Ui, lerp};

/// 등이 켜지고 꺼지는 시간(초). 빨강이 늦지 않게 짧다
const FADE: f32 = 0.15;

/// 속도 판 신호등의 기억. 한 프레임씩 끊기거나 뒤바뀌는 판단에 등이 깜박이지 않게 한다.
#[derive(Debug, Default)]
pub(crate) struct Signal {
    seen: Settle<TrafficLight>,
}

impl Signal {
    /// 빨강은 한 번만 보여도 차가 멈추기 시작하므로 기다리지 않는다. 초록은 이어질 때만 켜고, 놓친 색은 잠시 남긴다.
    pub(super) fn follow(&mut self, ui: &Ui<'_>, now: TrafficLight) -> Settled<TrafficLight> {
        let t = traffic_light::C3;
        let wait = |light: TrafficLight| match light {
            TrafficLight { red: true, .. } => 0.0,
            TrafficLight { green: true, .. } => t.wait_color,
            _ => t.wait_lost,
        };
        self.seen.follow(ui, now, wait, FADE)
    }
}

/// 속도 판이 앞 화면에서 이어받는 것.
#[derive(Debug, Default)]
pub(crate) struct Panel {
    signal: Signal,
    gap: Gap,
}

/// 아래 줄에서 모드와 통신 칸의 가운데. 제한속도 표지판은 두 칸에서 같은 거리에 둔다.
const MODE: f32 = 76.0;
const LINK: f32 = 318.0;
const LIMIT: f32 = f32::midpoint(MODE, LINK);

pub(super) fn draw(ui: &Ui<'_>, hud: &Hud, panel: &mut Panel, p: &mut Painter<'_>) {
    let rect = Rect::new(LEFT, ui.height() - PANEL_BOTTOM - 300.0, PANEL_WIDTH, 300.0);
    plate(p, rect, 34.0);
    let (x, y) = (rect.x, rect.y);
    let bar = Rect::new(x, y - 80.0, rect.w, 68.0);
    if let Some(naver) = &hud.naver {
        draw_naver(ui, naver, bar, p);
    } else if let Some((text, tone)) = &hud.overtake {
        draw_pill(ui, text, [AMBER, GREEN, BLUE][usize::from(*tone).min(2)], bar, p);
    }
    draw_set_speed(ui, hud, x, y, p);
    draw_light(panel.signal.follow(ui, hud.light), Rect::new(x + 396.0, y + 20.0, 62.0, 128.0), p);
    p.fill_rounded(Rect::new(x + 24.0, y + 166.0, rect.w - 48.0, 2.0), 1.0, INK.alpha(0.15));

    let row = y + 246.0;
    draw_mode(ui, hud, x + MODE, row, p);
    draw_limit(ui, hud, Point::new(x + LIMIT, y + 233.0), p);
    draw_link(ui, hud, x + LINK, row, p);
    panel.gap.draw(ui, hud, Point::new(x + 427.0, y + 234.0), p);
}

/// 설정속도와 차간의 색. 핸들을 잡아도 크루즈는 그대로 달리므로 페달을 밟을 때만 운전자의 색으로 바뀐다.
fn cruise_color(ui: &Ui<'_>, hud: &Hud) -> Rgba {
    let steered = ui.drive == DriveState::Override && !hud.cruise.pedal;
    if steered { DriveState::Engaged } else { ui.drive }.color()
}

/// 설정속도와 차간 단계가 바뀐 순간 가장 크게 커지는 배율
const POP: f32 = 1.17;

/// 차간 네 단계를 사각형 네 개로 보여준다. 두 줄로 놓고 오른쪽을 반 칸 높여, 왼쪽 아래부터 한 칸씩 올라가며 켜진다.
#[derive(Debug, Default)]
struct Gap {
    levels: [Phase; 4],
    changed: Change<u8>,
}

impl Gap {
    const W: f32 = 38.0;
    const H: f32 = 35.0;
    const STEP: [f32; 2] = [46.0, 43.0];
    const RADIUS: f32 = 8.0;

    /// 가까운 단계부터 센 `i`번째 칸의 자리. `k`는 단계가 바뀌어 커진 배율이다.
    fn cell(at: Point, i: u8, k: f32) -> Rect {
        let [right, up] = Self::STEP;
        let (side, row) = (f32::from(i % 2) - 0.5, f32::from(i / 2) - 0.5);
        // 네 칸의 한가운데가 `at`에 오게 왼쪽은 반의반 칸 내리고 오른쪽은 그만큼 올린다.
        let (x, y) = (side * right, -(row + side / 2.0) * up);
        Rect::new(at.x + (x - Self::W / 2.0) * k, at.y + (y - Self::H / 2.0) * k, Self::W * k, Self::H * k)
    }

    fn draw(&mut self, ui: &Ui<'_>, hud: &Hud, at: Point, p: &mut Painter<'_>) {
        let (gap, color) = (hud.gap, cruise_color(ui, hud));
        let k = lerp(1.0, POP, self.changed.follow(ui, (gap > 0).then_some(gap)));
        for (i, level) in (0..).zip(&mut self.levels) {
            let (cell, lit) = (Self::cell(at, i, k), level.follow(ui, i < gap).k);
            if lit < 0.99 {
                p.fill_rounded(cell, Self::RADIUS * k, DIM.alpha(0.28 * (1.0 - lit)));
            }
            if lit > 0.01 {
                p.faded(lit).fill_rounded(cell, Self::RADIUS * k, color);
            }
        }
    }
}

fn draw_set_speed(ui: &Ui<'_>, hud: &Hud, x: f32, y: f32, p: &mut Painter<'_>) {
    if !hud.cruise.hidden {
        let size: f32 = if hud.cruise.text.len() > 2 { 126.0 } else { 152.0 };
        let size = size * (250.0 / ui.number_width(&hud.cruise.text, size, weight::VALUE).max(1.0)).min(1.0);
        // 바뀐 순간 두 자리도 세 자리도 같은 비율로 커진다. 옆의 속도 제한 까닭을 덮지 않게 왼쪽으로 더 커진다.
        let pop = (1.0 + hud.cruise.pump * 7.0 / 110.0).min(POP);
        let x = x + 142.0 - (pop - 1.0) * 35.0;
        let look = Look::value(size * pop, cruise_color(ui, hud)).tracking(-3.0).centered().plain();
        ui.number(p, &hud.cruise.text, x, y + 142.0, look);
    }
    // 올리자는 물음은 초록, 줄이는 까닭은 노랑. 둘은 함께 오지 않는다.
    let beside = hud.offer.as_ref().map(|it| (it, GREEN)).or(hud.source.as_ref().map(|it| (it, AMBER)));
    if let Some(((name, speed), color)) = beside {
        // 긴 이름(SECTION)은 자르지 않고 설정속도와 신호등 사이에 들어가게 줄인다.
        let size = 34.0 * (118.0 / ui.text_width(name, 34.0, weight::TEXT).max(1.0)).min(1.0);
        ui.text(p, name, x + 328.0, y + 72.0, Look::text(size, color).centered().plain());
        // 세 자리는 설정속도와 신호등 사이에 들어가게 줄인다.
        let size = 66.0 * (114.0 / ui.number_width(speed, 66.0, weight::VALUE).max(1.0)).min(1.0);
        ui.number(p, speed, x + 328.0, y + 142.0, Look::value(size, color).centered().plain());
    }
}

/// 빨강과 초록 두 등. 꺼진 등도 흐리게 남긴다.
fn draw_light(light: Settled<TrafficLight>, body: Rect, p: &mut Painter<'_>) {
    let Settled { value: now, from, k } = light;
    let lit = |was: bool, is: bool| lerp(f32::from(u8::from(was)), f32::from(u8::from(is)), k);
    p.fill_rounded(body, 33.0, color::lens::BODY.alpha(0.82));
    p.stroke_rounded(body, 33.0, 2.0, INK.alpha(0.18));
    let r = if now.app { 25.0 } else { 22.0 };
    lamp(p, Point::new(body.center().x, body.y + 34.0), r, RED, lit(from.red, now.red));
    lamp(p, Point::new(body.center().x, body.y + 94.0), r, GREEN, lit(from.green, now.green));
}

fn draw_chip(ui: &Ui<'_>, text: &str, x: f32, y: f32, [back, ink]: [Rgba; 2], p: &mut Painter<'_>) {
    p.fill_rounded(Rect::new(x - 54.0, y - 25.0, 108.0, 50.0), 16.0, back);
    ui.text(p, text, x, y + 12.5, Look::value(34.0, ink).within(100.0).centered().plain());
}

fn draw_mode(ui: &Ui<'_>, hud: &Hud, x: f32, y: f32, p: &mut Painter<'_>) {
    const FERN: Rgba = Rgba::hex(0x1F9A63);
    let colors = match (hud.mode.kind, hud.mode.atc) {
        (1, _) | (5, false) => [FERN, INK],
        (2, _) => [Rgba::hex(0xC27A12), INK],
        (3, true) => [Rgba::hex(0xF6DC97), DARK],
        (3, false) => [INK.alpha(0.90), DARK],
        (4, _) => [Rgba::hex(0xCC3348), INK],
        // 자동 차선 변경이 켜져 있으면 짙은 노랑이다.
        (5, true) => [Rgba::hex(0xB98412), INK],
        _ => [BLUE, INK],
    };
    draw_chip(ui, if hud.mode.hidden { "" } else { &hud.mode.text }, x, y, colors, p);
    if let Some(remote) = hud.remote {
        draw_remote(ui, remote, x, y - 38.0, p);
    }
}

/// 블루투스 리모컨과 남은 전기.
fn draw_remote(ui: &Ui<'_>, remote: Remote, x: f32, y: f32, p: &mut Painter<'_>) {
    const SIZE: f32 = 28.0;
    let ink = match remote.battery {
        Some(..=10) => RED,
        Some(..=20) => AMBER,
        _ => INK,
    };
    let text = remote.battery.map(|battery| format!("{battery}%")).unwrap_or_default();
    let left = x - (ui.text_width(&text, SIZE, weight::TEXT) + SIZE * 0.75) / 2.0;
    let (w, h) = (SIZE * 0.24, SIZE * 0.45);
    p.icon(Point::new(left + w, y - SIZE * 0.36), BLUE.mix(INK, 0.25), None, |icon| {
        icon.stroke(SIZE * 0.12, Cap::Round, |path| {
            path.move_to(-w, -h * 0.5);
            path.line_to(w, h * 0.5);
            path.line_to(0.0, h);
            path.line_to(0.0, -h);
            path.line_to(w, -h * 0.5);
            path.line_to(-w, h * 0.5);
        });
    });
    ui.text(p, &text, left + SIZE * 0.75, y, Look::text(SIZE, ink).plain());
}

fn draw_link(ui: &Ui<'_>, hud: &Hud, x: f32, y: f32, p: &mut Painter<'_>) {
    if hud.wifi {
        ui.text(p, "Wi-Fi", x, y - 38.0, Look::text(29.0, INK).centered().plain());
    }
    match hud.apn {
        // 파랑은 순정 내비에 목적지가 있을 때만이다.
        3 => draw_chip(ui, "APN", x, y, [BLUE, INK], p),
        2 => draw_chip(ui, "APN", x, y, [INK.alpha(0.90), DARK], p),
        1 => draw_chip(ui, "APM", x, y, [INK.alpha(0.90), DARK], p),
        _ => {}
    }
}

/// 제한속도 표지판. 아래 줄의 높이를 다 쓰고, 단속 중이면 붉은 빛과 `CAM` 딱지를 더한다.
fn draw_limit(ui: &Ui<'_>, hud: &Hud, at: Point, p: &mut Painter<'_>) {
    const R: f32 = 58.0;
    /// 반지름 대비 흰 바탕과 숫자의 폭. 멀리서도 읽히게 숫자를 테두리 가까이까지 키운다
    const FACE: f32 = 0.765;
    const WIDE: [f32; 2] = [1.16, 1.36];
    let t = speed_limit::C3;
    if hud.limit.camera {
        p.glow(at, R * 1.7, R * 1.7, RED, 0.55);
    }
    p.fill_circle(at, R, t.face);
    p.fill_circle(at, R * t.ring_outer, t.ring);
    p.fill_circle(at, R * FACE, t.face);
    if hud.limit.value > 0 {
        let digits = hud.limit.value.to_string();
        let ink: InkBounds = ui.number_ink(&digits);
        let wide = WIDE[usize::from(digits.len() > 2)];
        let fit = FittedNumber { max_width: R * wide, max_size: R * WIDE[0], color: t.ink, ink };
        ui.fitted_number(p, &digits, at, fit);
    } else {
        ui.text(p, "-", at.x, at.y + R * 0.25, Look::value(R * 0.8, t.ink).centered().plain());
    }
    if hud.limit.camera {
        let tag = Rect::new(at.x - 45.0, at.y - R - 15.0, 90.0, 36.0);
        p.fill_rounded(tag, 13.0, RED);
        ui.text(p, "CAM", at.x, tag.y + 28.0, Look::value(27.0, INK).centered().plain());
    }
}

/// 자동 추월 문구.
fn draw_pill(ui: &Ui<'_>, text: &str, ink: Rgba, rect: Rect, p: &mut Painter<'_>) {
    plate(p, rect, 34.0);
    let size = 40.0 * (380.0 / ui.text_width(text, 40.0, weight::VALUE).max(1.0)).min(1.0);
    let left = rect.center().x - (ui.text_width(text, size, weight::VALUE) + 34.0) / 2.0;
    lamp(p, Point::new(left + 8.0, rect.center().y), 8.0, ink, 1.0);
    ui.text(p, text, left + 34.0, rect.center().y + size * 0.36, Look::value(size, ink).plain());
}

/// 내비 앱이 알려 준 신호등. 빨강 · 노랑 · 좌회전 · 직진과 남은 초다.
fn draw_naver(ui: &Ui<'_>, naver: &Naver, rect: Rect, p: &mut Painter<'_>) {
    plate(p, rect, 34.0);
    let y = rect.center().y;
    for (i, ink) in [RED, AMBER, GREEN, GREEN].into_iter().enumerate() {
        let (at, on) = (Point::new(rect.x + 44.0 + i as f32 * 68.0, y), naver.lamps[i]);
        if i != 2 {
            lamp(p, at, 20.0, ink, f32::from(u8::from(on)));
            continue;
        }
        p.fill_circle(at, 21.0, color::lens::BODY.alpha(0.82));
        if on {
            p.glow(at, 52.0, 52.0, ink, 0.50);
        }
        p.icon(at, if on { ink } else { ink.alpha(0.30) }, None, |icon| {
            icon.stroke(5.0, Cap::Round, |path| {
                path.move_to(11.0, 0.0);
                path.line_to(-10.0, 0.0);
                path.move_to(0.0, -9.0);
                path.line_to(-10.0, 0.0);
                path.line_to(0.0, 9.0);
            });
        });
    }
    let ink = if naver.shade > 0 { light_color(naver.shade) } else { INK.alpha(0.75) };
    ui.number(p, &naver.time, rect.x + 306.0, y + 17.0, Look::value(48.0, ink).plain());
}

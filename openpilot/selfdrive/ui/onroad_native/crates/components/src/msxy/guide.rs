//! 왼쪽 위 안내. 목적지 안내 판, 앞길 막대, 순정 내비의 회전, 도로 사건. `onroad/turn_info_hud.py`

use model::Hud;
use model::hud::{Distance, Route, RouteBar, TrafficEvent, Turn, TurnIcon};
use scene::{Painter, Point, Rect, Rgba};

use super::{AMBER, DIM, EDGE, GREEN, INK, LEFT, RED, SUB, marks, plate};
use crate::tokens::font::weight;
use crate::{Look, Ui};

const X: f32 = LEFT;
const WIDTH: f32 = 640.0;
/// 막대는 판의 양옆을 이만큼 비운다
const BAR_PAD: f32 = 37.0;
const BAR_HEIGHT: f32 = 20.0;

pub(super) fn draw(ui: &Ui<'_>, hud: &Hud, p: &mut Painter<'_>) {
    if let Some(route) = &hud.route {
        draw_route(ui, route, p);
    }
    if let Some(bar) = &hud.bar {
        plate(p, Rect::new(X, EDGE + 24.0, WIDTH, 80.0), 30.0);
        draw_bar(ui, bar, EDGE + 67.0, p);
    }
    if let Some(turn) = &hud.turn {
        draw_turn(ui, turn, p);
    }
    if let Some(event) = &hud.event {
        draw_event(ui, event, p);
    }
}

/// 숫자는 크게, 단위는 작게 적고 폭을 돌려준다.
fn measure(ui: &Ui<'_>, p: &mut Painter<'_>, distance: &Distance, x: f32, y: f32, size: f32) -> f32 {
    let (number, unit) = distance;
    let digits = ui.number_width(number, size, weight::VALUE) + size * 0.10;
    ui.number(p, number, x, y, Look::value(size, INK).plain());
    ui.text(p, unit, x + digits, y, Look::text(size * 0.62, SUB).plain());
    digits + ui.text_width(unit, size * 0.62, weight::TEXT)
}

fn draw_route(ui: &Ui<'_>, route: &Route, p: &mut Painter<'_>) {
    plate(p, Rect::new(X, EDGE + 24.0, WIDTH, 253.0), 30.0);
    let arrow = X + 104.0;
    if route.turn > 0 && route.icon {
        marks::arrow(ui, p, route.turn, Point::new(arrow, EDGE + 100.0), 104.0, GREEN);
    }
    if let Some((number, unit)) = &route.distance {
        let digits = ui.number_width(number, 46.0, weight::VALUE) + 4.0;
        let left = arrow - (digits + ui.text_width(unit, 30.0, weight::TEXT)) / 2.0;
        ui.number(p, number, left, EDGE + 196.0, Look::value(46.0, INK).plain());
        ui.text(p, unit, left + digits, EDGE + 196.0, Look::text(30.0, SUB).plain());
    }
    p.fill_rounded(Rect::new(X + 200.0, EDGE + 52.0, 2.0, 138.0), 1.0, INK.alpha(0.16));
    let room = WIDTH - 228.0 - 24.0;
    ui.text(p, &route.arrival, X + 228.0, EDGE + 108.0, Look::value(52.0, INK).within(room).plain());
    ui.text(p, &route.remaining, X + 228.0, EDGE + 176.0, Look::text(44.0, SUB).within(room).plain());
    if let Some(bar) = &route.bar {
        draw_bar(ui, bar, EDGE + 233.0, p);
    }
}

fn traffic_color(code: u8) -> Rgba {
    match code {
        1 => Rgba::hex(0x22B573),
        2 => AMBER,
        3 => RED,
        _ => DIM.alpha(0.55),
    }
}

/// 앞길 막대. 온 만큼은 어둡고 남은 길은 소통 색이다.
fn draw_bar(ui: &Ui<'_>, bar: &RouteBar, y: f32, p: &mut Painter<'_>) {
    let (x, w, h) = (X + BAR_PAD, WIDTH - BAR_PAD * 2.0, BAR_HEIGHT);
    let r = h / 2.0;
    let at = |share: f32| x + w * share.clamp(0.0, 1.0);
    p.fill_rounded(Rect::new(x, y, w, h), r, DIM.alpha(0.45));
    for &(start, end, code) in &bar.parts {
        let (mut from, mut to) = (at(start), at(end));
        // 막대의 양끝만 둥글다.
        for (is_end, cap) in [(start <= 0.0, x), (end >= 1.0, x + w - h)] {
            if is_end && to - from >= h {
                p.fill_rounded(Rect::new(cap, y, h, h), r, traffic_color(code));
                (from, to) = (from.max(x + r), to.min(x + w - r));
            }
        }
        p.fill_rect(Rect::new(from, y, to - from, h), traffic_color(code));
    }
    let done = at(bar.travelled);
    if bar.travelled > 0.0 {
        // 소통을 모르면 온 길만 칠한다.
        let color = if bar.plain { Rgba::hex(0x2FA9A0) } else { Rgba::hex(0x3A3D40) };
        p.fill_rounded(Rect::new(x, y, (done - x).max(h), h), r, color);
    }
    for mark in &bar.marks {
        p.fill_rounded(Rect::new(at(*mark) - 2.0, y - 16.0, 4.0, h + 19.0), 2.0, INK);
    }
    p.icon(Point::new(done.max(x + 2.0), y - 7.0), INK, None, |icon| {
        icon.fill(|path| {
            path.move_to(0.0, 0.0);
            path.line_to(12.0, -17.0);
            path.line_to(-12.0, -17.0);
            path.close();
        });
    });
    ui.text(p, &bar.label, x + w, y - 13.0, Look::text(27.0, SUB).right().plain());
}

fn draw_turn(ui: &Ui<'_>, turn: &Turn, p: &mut Painter<'_>) {
    plate(p, Rect::new(X, EDGE + 116.0, 330.0, 150.0), 30.0);
    if turn.shown {
        let kind = match turn.icon {
            TurnIcon::TurnL => 1,
            TurnIcon::TurnR => 2,
            TurnIcon::LaneChangeL => 3,
            TurnIcon::LaneChangeR => 4,
            TurnIcon::Roundabout => 5,
        };
        let p = &mut p.faded(turn.alpha);
        marks::arrow(ui, p, kind, Point::new(X + 82.0, EDGE + 191.0), 92.0, GREEN);
    }
    measure(ui, p, &turn.distance, X + 152.0, EDGE + 212.0, 58.0);
}

fn draw_event(ui: &Ui<'_>, event: &TrafficEvent, p: &mut Painter<'_>) {
    let TrafficEvent { y, w, h, .. } = *event;
    // 파이썬은 기존 화면의 자리를 준다. 왼쪽 판들과 같이 옮긴다.
    let x = event.x + LEFT - (EDGE + 20.0);
    plate(p, Rect::new(x, y, w, h), 30.0);
    let [r, g, b] = event.color.map(u32::from);
    let color = Rgba::hex(r << 16 | g << 8 | b);
    let center = Point::new(x + 56.0, y + h / 2.0);
    p.glow(center, 82.0, 82.0, color, 0.22);
    marks::shapes(p, &event.icon, center, 84.0, color);
    let (left, room) = (x + 112.0, w - 112.0 - 14.0);
    let name = ui.text_width(&event.name, 48.0, weight::VALUE);
    let size = 48.0 * (room / name.max(1.0)).min(1.0);
    ui.text(p, &event.name, left, y + 64.0, Look::value(size, color.mix(INK, 0.12)).plain());
    measure(ui, p, &event.distance, left, y + 126.0, 48.0);
}

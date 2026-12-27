//! 가운데와 가장자리. 현재속도, 방향 표시, 차로, 깜빡이 상자, 네 귀의 글자.

use model::Hud;
use model::hud::CenterIcon;
use scene::{Cap, Painter, Point, Rect};

use super::{AMBER, BLUE, DIM, EDGE, GREEN, INK, RED, SUB, marks, plate};
use crate::guide::lane_arrow;
use crate::tokens::color;
use crate::{Look, Ui, round};

/// 가운데 위 현재속도. 파이썬 값이 끊겨도 남는다.
pub(super) fn draw_speed(ui: &Ui<'_>, p: &mut Painter<'_>) {
    let ink = match ui.now.hud.as_ref().filter(|hud| hud.live).map_or(0, |hud| hud.speed_tone) {
        0 => INK,
        1 => AMBER,
        _ => RED,
    };
    let (x, speed) = (ui.width() / 2.0, round(ui.speed(ui.now.car.speed_kph)));
    ui.number(p, &speed.to_string(), x, EDGE + 192.0, Look::value(204.0, ink).tracking(-4.0).centered());
    let unit = if ui.now.settings.metric { "km/h" } else { "mph" };
    let look = Look::text(44.0, if ink == INK { SUB } else { ink }).centered();
    ui.text(p, unit, x, EDGE + 244.0, look);
}

/// 화면 가운데 방향 표시. 핸들을 기다릴 때는 핸들과 노란 꺾쇠, 옮기는 동안은 그쪽으로 흐르는 초록 꺾쇠다.
pub(super) fn draw_center(ui: &Ui<'_>, hud: &Hud, p: &mut Painter<'_>) {
    let at = Point::new(ui.width() / 2.0, CENTER_Y);
    let waits = hud.icons.iter().any(|(icon, _)| *icon == CenterIcon::Steer);
    for &(icon, dx) in &hud.icons {
        match icon {
            CenterIcon::Steer => marks::wheel(p, at, 168.0, 0.0, INK),
            CenterIcon::Inhibit => marks::warning(p, at, 176.0, RED),
            CenterIcon::LaneChangeL => draw_chevrons(p, at, -1.0, dx, waits),
            CenterIcon::LaneChangeR => draw_chevrons(p, at, 1.0, dx, waits),
            // 기존 화면의 두 그림은 비어 있다. 깜빡이는 양옆 상자가 알린다.
            CenterIcon::BlinkerL | CenterIcon::BlinkerR => {}
        }
    }
}

/// 가운데 표시의 높이. 앞차와 현재속도 사이다
const CENTER_Y: f32 = 392.0;
/// 파이썬이 꺾쇠를 흘리기 시작하는 자리(px). `onroad/desire_draw.py` `OFFSET_READY`
const FLOW_FROM: i32 = 400;

/// 가려는 쪽으로 갈수록 옅은 세 꺾쇠.
fn draw_chevrons(p: &mut Painter<'_>, at: Point, side: f32, dx: i32, waits: bool) {
    let (first, ink) = if waits { (158.0, AMBER) } else { (-70.0, GREEN) };
    let flowed = (dx.abs() - FLOW_FROM).max(0) as f32;
    for (i, alpha) in [1.0, 0.68, 0.38].into_iter().enumerate() {
        let x = at.x + side * (first + flowed + i as f32 * 70.0);
        for (width, tone) in [(36.0, color::SCRIM.alpha(0.55 * alpha)), (24.0, ink.alpha(alpha))] {
            p.icon(Point::new(x, at.y), tone, None, |icon| {
                icon.stroke(width, Cap::Round, |path| {
                    path.move_to(-side * 25.0, -56.0);
                    path.line_to(side * 25.0, 0.0);
                    path.line_to(-side * 25.0, 56.0);
                });
            });
        }
    }
}

/// 차로 안내가 놓이는 자리. 없으면 `None`이다.
pub(super) fn lanes_place(ui: &Ui<'_>, hud: &Hud) -> Option<Rect> {
    let width = (ui.width() - EDGE * 2.0 - 515.0).min(790.0);
    let (x, y) = (ui.width() - EDGE - width - 10.0, ui.height() - EDGE - 346.0);
    (!hud.lanes.is_empty() && ui.width() >= 1260.0).then_some(Rect::new(x, y, width, 104.0))
}

/// 내비 앱의 차로 안내. 초록은 추천, 파랑은 갈 수 있는 차로다.
pub(super) fn draw_lanes(ui: &Ui<'_>, hud: &Hud, rect: Rect, p: &mut Painter<'_>) {
    let count = hud.lanes.len() as f32;
    plate(p, rect, 30.0);
    let (room, gap, tall) = (rect.w - 150.0, 8.0, 78.0);
    let cell = ((room - gap * (count - 1.0)) / count).min(68.0);
    let left = rect.x + 16.0 + (room - cell * count - gap * (count - 1.0)) / 2.0;
    for (i, &(turn, kind)) in hud.lanes.iter().enumerate() {
        let (fill, ink) = match kind {
            2 => (GREEN.dim(0.72).alpha(0.88), INK),
            1 => (BLUE.dim(0.80).alpha(0.80), INK),
            _ => (DIM.alpha(0.34), SUB.alpha(0.70)),
        };
        let at = Rect::new(left + i as f32 * (cell + gap), rect.center().y - tall / 2.0, cell, tall);
        p.fill_rounded(at, 14.0, fill);
        lane_arrow::draw(p, i32::from(turn), at.center(), cell.min(tall) * 0.78, ink);
    }
    let count = format!("-/{}", hud.lanes.len());
    ui.text(
        p,
        &count,
        rect.right() - 74.0,
        rect.center().y + 15.0,
        Look::value(42.0, INK).centered().plain(),
    );
}

/// 가장자리. 깜빡이 상자는 실제 등과 같이 켜지고 꺼진다. `onroad/augmented_road_view.py` `_draw_border_carrot`
pub(super) fn draw_border(ui: &Ui<'_>, hud: &Hud, p: &mut Painter<'_>) {
    const TALL: f32 = 200.0;
    /// 조향과 감속 막대의 굵기
    const THICK: f32 = 14.0;
    let (width, height) = (ui.width(), ui.height());
    let k = width / crate::size(ui.device).0;
    if hud.decel > 0.0 {
        let wide = hud.decel * k;
        p.glow(Point::new(width / 2.0, height), wide * 0.6, 60.0, RED, 0.30);
        let bar = Rect::new((width - wide) / 2.0, height - THICK, wide, THICK);
        p.fill_rounded(bar, THICK / 2.0, RED);
    }
    if hud.steer.1 > 0.0 {
        p.fill_rounded(Rect::new(hud.steer.0 * k, 0.0, hud.steer.1 * k, THICK), THICK / 2.0, AMBER);
    }
    for (x, lamp) in [(0.0, hud.lamps[0]), (width - EDGE, hud.lamps[1])] {
        let rect = Rect::new(x, (height - TALL) / 2.0, EDGE, TALL);
        match lamp {
            0 => {}
            1 => p.fill_rounded(rect, 10.0, color::SURFACE.alpha(0.80)),
            _ => {
                p.glow(rect.center(), 130.0, TALL * 0.8, AMBER, 0.42);
                p.fill_rounded(rect, 10.0, AMBER);
            }
        }
    }
    let [top_left, top_right, bottom_left, bottom_right] = &hud.corners;
    let (top, bottom, look) = (30.0, height - 9.0, Look::text(27.0, INK));
    ui.text(p, top_left, EDGE, top, look);
    ui.text(p, top_right, width - EDGE, top, look.right());
    ui.text(p, bottom_left, EDGE, bottom, look);
    ui.text(p, bottom_right, width - EDGE, bottom, look.right());
}

/// 설정 `ShowDebugUI`의 개발용 한 줄.
pub(super) fn draw_debug(ui: &Ui<'_>, hud: &Hud, p: &mut Painter<'_>) {
    let look = Look::text(25.0, INK).within(ui.width() - EDGE * 2.0).right();
    ui.text(p, &hud.debug, ui.width() - EDGE, ui.height() - EDGE - 12.0, look);
}

//! 이 브랜치의 화면. 무엇을 보일지와 자리는 기존 화면(`onroad/hud_renderer.py`)과 같고 그림만 모던이다.
//!
//! 값은 파이썬이 정해 [`Hud`]로 준다. 자리는 테두리 [`EDGE`] 안쪽의 기존 자리를 옮긴 화면 px 이다.

mod guide;
mod marks;
mod panel;
pub(crate) mod road;
mod side;
mod view;

use scene::{Painter, Point, Rect, Rgba};

pub(crate) use panel::Signal;

use crate::layout::NoticeCards;
use crate::tokens::color;
use crate::{Ui, lerp};

const INK: Rgba = Rgba::hex(0xF7F5F2);
const SUB: Rgba = Rgba::hex(0xC9C4BA);
const DIM: Rgba = Rgba::hex(0x8E8A82);
const DARK: Rgba = Rgba::hex(0x1C1B19);
const GREEN: Rgba = Rgba::hex(0x2BE08A);
const AMBER: Rgba = Rgba::hex(0xF5B83C);
const RED: Rgba = Rgba::hex(0xF4405A);
const BLUE: Rgba = Rgba::hex(0x4F9DF7);

/// 기존 화면의 테두리 폭
const EDGE: f32 = 30.0;
/// 왼쪽 위와 아래 판의 왼쪽 끝. 기존 자리보다 화면 가장자리에 가깝다
const LEFT: f32 = 20.0;
/// 오른쪽 정보와 화면 오른쪽 끝 사이. 왼쪽과 같다
const RIGHT: f32 = 20.0;
/// 오른쪽 아래 타이어 그림의 자리와 화면 아래 끝 사이
const BOTTOM: f32 = 20.0;
/// 왼쪽 아래 속도 판과 화면 아래 끝 사이. 판 위의 신호등 줄과 자동 추월 문구도 함께 움직인다
const PANEL_BOTTOM: f32 = 27.0;
/// 왼쪽 아래 속도 판의 폭
const PANEL_WIDTH: f32 = 480.0;
/// 현재속도의 단위까지 끝나는 높이. 앞차 박스는 이보다 올라가지 않는다
pub(crate) const SPEED_END: f32 = 290.0;

/// 알림 카드가 놓일 수 있는 양끝. 왼쪽 아래 속도 판과 오른쪽 타이어 그림 사이다.
pub(crate) fn card_span(ui: &Ui<'_>) -> (f32, f32) {
    (LEFT + PANEL_WIDTH + 24.0, ui.width() - RIGHT - 246.0)
}

/// 알림 카드의 바닥.
pub(crate) fn card_bottom(ui: &Ui<'_>) -> f32 {
    ui.height() - 44.0
}

/// 디버그 그래프의 자리. 안내 판과 신호 줄 사이다.
pub(crate) const PLOT: Rect = Rect::new(EDGE + 20.0, 334.0, 636.0, 298.0);

/// 도로를 그린 다음, 알림 카드 앞에 그린다.
pub(crate) fn draw(ui: &Ui<'_>, cards: &NoticeCards, signal: &mut Signal, p: &mut Painter<'_>) {
    view::draw_speed(ui, p);
    let Some(hud) = ui.now.hud.as_ref().filter(|hud| hud.live) else { return };
    view::draw_border(ui, hud, p);
    view::draw_center(ui, hud, p);
    guide::draw(ui, hud, p);
    // 알림 카드가 오면 차로 안내가 비킨다.
    let is_free = |lanes: &Rect| !cards.rects.iter().any(|card| card.overlaps(lanes));
    let lanes = view::lanes_place(ui, hud).filter(is_free);
    side::draw(ui, hud, lanes, p);
    if let Some(lanes) = lanes {
        view::draw_lanes(ui, hud, lanes, p);
    }
    panel::draw(ui, hud, signal, p);
    view::draw_debug(ui, hud, p);
    if hud.reverse {
        // 후진 중에는 알림만 남기고 모두 어둡게 한다.
        p.fill_rect(Rect::new(0.0, 0.0, ui.width(), ui.height()), Rgba::hex(0).alpha(0.706));
    }
}

/// 글자를 올리는 어두운 판.
fn plate(p: &mut Painter<'_>, rect: Rect, radius: f32) {
    p.soft_shadow(rect, radius, 6.0, 26.0, color::SCRIM.alpha(0.42));
    p.fill_rounded(rect, radius, color::SURFACE.alpha(0.66));
    p.stroke_rounded(rect.grown(-1.0), radius - 1.0, 2.0, INK.alpha(0.20));
}

/// 신호 색 번호. 0 모름 · 1 빨강 · 2 초록 · 3 노랑
fn light_color(code: u8) -> Rgba {
    match code {
        1 => RED,
        2 => GREEN,
        3 => AMBER,
        _ => DIM,
    }
}

/// 켜지면 둘레로 빛이 번지는 등. `lit`는 켜진 정도 0 ~ 1 이다.
fn lamp(p: &mut Painter<'_>, at: Point, r: f32, ink: Rgba, lit: f32) {
    if lit > 0.0 {
        p.glow(at, r * 2.6, r * 2.6, ink, 0.50 * lit);
    }
    p.fill_circle(at, r * lerp(1.0, 1.08, lit), ink.alpha(lerp(0.20, 1.0, lit)));
    if lit > 0.0 {
        p.fill_circle(Point::new(at.x - r * 0.26, at.y - r * 0.26), r * 0.28, INK.alpha(0.42 * lit));
    }
}

#[cfg(test)]
mod tests;

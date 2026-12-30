//! 오른쪽 핸들, 기기 상태, 타이어 공기압. `onroad/hud_renderer.py` `_draw_carrot_device_state`, `_draw_tpms`

use model::Hud;
use model::hud::Tires;
use scene::{Painter, Point, Rect};

use super::{BOTTOM, EDGE, INK, RED, RIGHT, SUB, marks};
use crate::state::DriveState;
use crate::status::recording;
use crate::{Look, Ui};

/// `lanes`는 차로 안내의 자리다. 그 아래에 깔릴 상태 줄은 뺀다.
pub(super) fn draw(ui: &Ui<'_>, hud: &Hud, lanes: Option<Rect>, p: &mut Painter<'_>) {
    let x = ui.width() - RIGHT - 100.0;
    draw_wheel(ui, hud, Point::new(x, EDGE + 109.0), p);
    for (i, (name, value, bad)) in hud.device.iter().enumerate() {
        let y = EDGE + 340.0 + i as f32 * 130.0;
        if lanes.is_some_and(|lanes| y > lanes.y) {
            continue;
        }
        ui.text(p, name, x, y - 62.0, Look::text(34.0, SUB).centered());
        ui.text(p, value, x, y - 4.0, Look::value(58.0, if *bad { RED } else { INK }).centered());
    }
    let Some(tires) = &hud.tires else { return };
    if matches!(tires.place, 1 | 3) {
        draw_tires(ui, tires, Point::new(x - 5.0, EDGE + 130.0), p);
    }
    if tires.has_car() {
        let at = Point::new(x - 5.0, ui.height() - BOTTOM - 107.0);
        // 차 그림이 녹화 버튼이다. 누르는 자리는 `screen/touch.rs`
        if ui.now.recording {
            recording::draw_centered(ui, [at.x, at.y - 104.0], 0.62, p);
        }
        marks::car(p, at, 150.0, tires.door);
        draw_tires(ui, tires, at, p);
    }
}

/// 켜지면 당근색이고 켤 수 없으면 흐리다. 신호에 서려고 할 때는 그 말을 아래에 적는다.
fn draw_wheel(ui: &Ui<'_>, hud: &Hud, at: Point, p: &mut Painter<'_>) {
    let wheel = &hud.wheel;
    let ink = if wheel.on { DriveState::Engaged.color() } else { SUB };
    let seen = if wheel.on || wheel.ready { 1.0 } else { 0.6 };
    marks::wheel(&mut p.faded(seen), at, 124.0, wheel.angle, ink);
    if wheel.experimental {
        ui.text(p, "E2E", at.x, at.y + 98.0, Look::value(30.0, DriveState::Engaged.color()).centered());
    }
}

fn draw_tires(ui: &Ui<'_>, tires: &Tires, at: Point, p: &mut Painter<'_>) {
    for (i, (value, low)) in tires.values.iter().zip(tires.low).enumerate() {
        let dx = if i % 2 == 0 { -80.0 } else { 80.0 };
        let dy = if i < 2 { -61.0 } else { 64.0 };
        ui.number(p, value, at.x + dx, at.y + dy, Look::value(42.0, if low { RED } else { INK }).centered());
    }
}

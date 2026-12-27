//! 도로에 붙는 표시. 도로 카메라가 본 신호등과 레이더만 본 느린 물체.

use scene::{Cap, Painter, Point, Rect, Rgba};

use super::AMBER;
use crate::road::{Eye, RoadScene};
use crate::tokens::color::status;
use crate::{Look, Ui, point_at};

/// 도로 카메라 장면에서 찾은 신호등. 화면에 깔린 장면이 도로 카메라가 아니면 그리지 않는다.
/// `onroad/signal_boxes.py`
pub(crate) fn draw_signals(ui: &Ui<'_>, video: Rect, p: &mut Painter<'_>) {
    let Some(boxes) = ui.now.hud.as_ref().filter(|hud| hud.live).and_then(|hud| hud.boxes.as_ref()) else {
        return;
    };
    for found in &boxes.list {
        let [x0, y0, x1, y1] = found.at;
        let (w, h) = ((x1 - x0) * video.w, (y1 - y0) * video.h);
        let rect = Rect::new(video.x + x0 * video.w, video.y + y0 * video.h, w, h);
        let [r, g, b, a] = found.color;
        let rgb = [r, g, b].into_iter().fold(0, |rgb, v| rgb << 8 | u32::from(v));
        let ink = Rgba::hex(rgb).alpha(f32::from(a) / 255.0);
        if found.dashed {
            draw_dashed(p, rect, found.width, ink);
        } else {
            p.stroke_rounded(rect, 2.0, found.width, ink);
        }
        let label = Look::text(22.0, ink);
        ui.text(p, &found.label, rect.x.max(video.x + 2.0), (rect.y - 6.0).max(22.0), label);
    }
}

/// 잠시 놓쳐 짐작으로 두는 상자.
fn draw_dashed(p: &mut Painter<'_>, rect: Rect, width: f32, ink: Rgba) {
    let (right, bottom) = (rect.w, rect.h);
    p.icon(Point::new(rect.x, rect.y), ink, None, |icon| {
        icon.stroke(width, Cap::Butt, |path| {
            for ((x0, y0), (x1, y1)) in [
                ((0.0, 0.0), (right, 0.0)),
                ((right, 0.0), (right, bottom)),
                ((right, bottom), (0.0, bottom)),
                ((0.0, bottom), (0.0, 0.0)),
            ] {
                let length: f32 = (x1 - x0 + y1 - y0).abs();
                let count = (length / (width * 6.0)).ceil().max(1.0);
                for i in 0..count as usize {
                    let (from, to) = (i as f32 / count, (i as f32 + 0.66) / count);
                    path.move_to(x0 + (x1 - x0) * from, y0 + (y1 - y0) * from);
                    path.line_to(x0 + (x1 - x0) * to, y0 + (y1 - y0) * to);
                }
            }
        });
    });
}

const OBJECT_WIDTH: f32 = 1.0;
const OBJECT_HEIGHT: f32 = 1.7;

/// 내 차로 앞에서 천천히 움직이는 것. 앞차로 잡히면 앞차 박스가 대신한다. `onroad/slow_object_mark.py`
pub(crate) fn draw_slow_object(ui: &Ui<'_>, scene: &RoadScene<'_>, p: &mut Painter<'_>) {
    let Some(slow) = ui.now.hud.as_ref().filter(|hud| hud.live).and_then(|hud| hud.slow.as_ref()) else {
        return;
    };
    if scene.road.path.is_empty() {
        return;
    }
    let ground = point_at(&scene.road.path, slow.distance).z + crate::tokens::path::C3.lift;
    let at = |left: f32, height: f32| scene.projection.project(slow.distance, left, ground - height);
    let half = OBJECT_WIDTH / 2.0;
    let points = (at(-slow.left - half, 0.0), at(-slow.left + half, 0.0), at(-slow.left, OBJECT_HEIGHT));
    let (Some(left), Some(right), Some(top)) = points else { return };
    let (width, bottom) = ((right.x - left.x).max(40.0), (left.y + right.y) / 2.0);
    let height = (bottom - top.y).clamp(64.0, 380.0);
    let rect = Rect::new((left.x + right.x - width) / 2.0, bottom - height, width, height);
    // 이것 때문에 줄이는 중이면 안이 붉다.
    let inside = if slow.braking { status::DANGER.alpha(0.26) } else { AMBER.alpha(0.16) };
    p.fill_rounded(rect, 14.0, inside);
    p.glow(rect.center(), rect.w, rect.h * 0.7, AMBER, 0.20);
    p.stroke_rounded(rect, 14.0, 6.0, AMBER);
    ui.text(p, &slow.speed, rect.center().x, rect.y - 14.0, Look::value(38.0, AMBER).centered());
}

/// 화면에 깔린 장면이 도로 카메라의 것인지.
pub(crate) fn sees_signals(video: Option<Eye>) -> bool {
    video == Some(Eye::Road)
}

//! 여러 자리가 함께 쓰는 그림.

use core::f32::consts::PI;

use model::hud::{Paint, Shape};
use scene::{Cap, IconBuilder, Painter, Point, Rect, Rgba, Under};

use super::{INK, RED, SUB};
use crate::Ui;
use crate::guide::turn_arrow::{self, WordFit};
use crate::tokens::color;

/// `carrotMan.xTurnInfo` 의 회전교차로
const ROUNDABOUT: i32 = 5;

/// 안내 화살표. 번호는 `carrotMan.xTurnInfo` 다.
pub(super) fn arrow(ui: &Ui<'_>, p: &mut Painter<'_>, turn: i32, at: Point, size: f32, ink: Rgba) {
    p.glow(at, size * 0.95, size * 0.95, ink, 0.20);
    match turn {
        ROUNDABOUT => roundabout(ui, p, at, size, ink),
        _ => turn_arrow::draw(ui, p, turn, at, size, ink, WordFit { size: size * 0.62, width: size * 1.3 }),
    }
}

/// 회전교차로. 오른쪽 통행이라 시계 반대 방향으로 돈다.
fn roundabout(ui: &Ui<'_>, p: &mut Painter<'_>, at: Point, size: f32, ink: Rgba) {
    let (s, y) = (size, 0.10 * size);
    let r = 0.25 * s;
    p.icon(at, ink.alpha(ink.a * 0.42), None, |icon| {
        icon.stroke(s * 0.10, Cap::Butt, |path| {
            path.move_to(0.0, y - r);
            path.arc(0.0, y, r, -PI / 2.0, -PI);
        });
    });
    let under = Under { shadow_alpha: 0.0, ..ui.under(size) };
    p.icon(at, ink, Some(under), |icon| {
        icon.stroke(s * 0.17, Cap::Butt, |path| {
            path.move_to(0.0, 0.56 * s);
            path.line_to(0.0, y + r);
            path.arc(0.0, y, r, PI / 2.0, -PI);
            path.line_to(0.0, -0.22 * s);
        });
        icon.fill(|path| {
            path.move_to(0.0, -0.56 * s);
            path.line_to(0.27 * s, -0.20 * s);
            path.line_to(-0.27 * s, -0.20 * s);
            path.close();
        });
    });
}

/// 그림을 다시 만들지 않게 핸들 각도를 끊어 읽는 간격(도)
const WHEEL_STEP: f32 = 2.0;

/// 핸들. `turned`는 핸들 각도(도)이고 왼쪽이 양수다.
pub(super) fn wheel(p: &mut Painter<'_>, at: Point, size: f32, turned: f32, ink: Rgba) {
    const HUB: [(f32, f32); 10] = [
        (-0.80, -0.16),
        (0.80, -0.16),
        (0.80, 0.10),
        (0.34, 0.22),
        (0.16, 0.44),
        (0.13, 0.80),
        (-0.13, 0.80),
        (-0.16, 0.44),
        (-0.34, 0.22),
        (-0.80, 0.10),
    ];
    let r = size / 2.0;
    let (sin, cos) = (-(turned / WHEEL_STEP).round() * WHEEL_STEP).rem_euclid(360.0).to_radians().sin_cos();
    p.soft_shadow(Rect::new(at.x - r, at.y - r, size, size), r, 4.0, 22.0, color::SCRIM.alpha(0.55));
    let under = Under {
        color: color::SCRIM,
        outline: size * 0.022,
        outline_alpha: 0.85,
        shadow_alpha: 0.0,
        shadow_shift: Point::default(),
        shadow_sigma: 0.0,
    };
    p.icon(at, ink, Some(under), |icon| {
        icon.stroke(size * 0.115, Cap::Butt, |path| path.circle(0.0, 0.0, r * 0.88));
        icon.fill(|path| trace(path, HUB.map(|(x, y)| (r * (x * cos - y * sin), r * (x * sin + y * cos)))));
    });
}

/// 느낌표가 든 세모.
pub(super) fn warning(p: &mut Painter<'_>, at: Point, size: f32, ink: Rgba) {
    p.glow(at, size, size, ink, 0.22);
    p.icon(at, ink, None, |icon| {
        let corners = [(0.0, -0.36 * size), (0.42 * size, 0.36 * size), (-0.42 * size, 0.36 * size)];
        icon.fill(|path| trace(path, corners));
        icon.stroke(size * 0.12, Cap::Round, |path| {
            path.move_to(0.0, -0.36 * size);
            path.line_to(0.42 * size, 0.36 * size);
            path.line_to(-0.42 * size, 0.36 * size);
            path.line_to(0.0, -0.36 * size);
        });
    });
    let bar = Rect::new(at.x - size * 0.045, at.y - size * 0.14, size * 0.09, size * 0.28);
    p.fill_rounded(bar, size * 0.045, INK);
    p.fill_circle(Point::new(at.x, at.y + size * 0.27), size * 0.056, INK);
}

/// 점들을 이은 닫힌 꼴.
fn trace(path: &mut IconBuilder<'_>, points: impl IntoIterator<Item = (f32, f32)>) {
    for (i, (x, y)) in points.into_iter().enumerate() {
        if i == 0 { path.move_to(x, y) } else { path.line_to(x, y) }
    }
    path.close();
}

/// 위에서 본 차. `door`면 문이 열린 빨간 차다.
pub(super) fn car(p: &mut Painter<'_>, at: Point, h: f32, door: bool) {
    let w = h * 0.47;
    let ink = if door { RED } else { INK };
    let body = Rect::new(at.x - w / 2.0, at.y - h / 2.0, w, h);
    p.soft_shadow(body, w * 0.4, 3.0, 18.0, color::SCRIM.alpha(0.6));
    for side in [-1.0, 1.0] {
        let x = at.x + side * w * 0.56;
        p.fill_rounded(Rect::new(x - 8.0, at.y - h * 0.17, 16.0, 9.0), 4.0, ink);
        if door {
            p.icon(Point::new(at.x + side * w * 0.5, at.y - h * 0.08), ink, None, |icon| {
                icon.stroke(h * 0.045, Cap::Round, |path| {
                    path.move_to(0.0, 0.0);
                    path.line_to(side * w * 0.52, h * 0.17);
                });
            });
        }
    }
    p.fill_rounded(body, w * 0.40, ink);
    p.icon(at, Rgba::hex(0x2A2F35), None, |icon| {
        icon.fill(|path| {
            path.move_to(-0.36 * w, -0.13 * h);
            path.quad_to(0.0, -0.25 * h, 0.36 * w, -0.13 * h);
            path.line_to(0.29 * w, -0.02 * h);
            path.quad_to(0.0, -0.06 * h, -0.29 * w, -0.02 * h);
            path.close();
        });
        icon.fill(|path| {
            path.move_to(-0.29 * w, 0.24 * h);
            path.quad_to(0.0, 0.27 * h, 0.29 * w, 0.24 * h);
            path.line_to(0.34 * w, 0.33 * h);
            path.quad_to(0.0, 0.39 * h, -0.34 * w, 0.33 * h);
            path.close();
        });
    });
    p.fill_rounded(Rect::new(at.x - w * 0.29, at.y - h * 0.005, w * 0.58, h * 0.215), 6.0, SUB.alpha(0.55));
}

/// 파이썬이 정한 100 × 100 칸의 그림을 `size` 크기로 그린다. `carrot_hud/traffic_event_hud.py` `icon`
pub(super) fn shapes(p: &mut Painter<'_>, list: &[Shape], center: Point, size: f32, category: Rgba) {
    let k = size / 100.0;
    let place = |x: f32, y: f32| ((x - 50.0) * k, (y - 50.0) * k);
    let ink = |paint: &Paint| match paint {
        Paint::Category => category,
        Paint::White => INK,
        Paint::Dark => Rgba::hex(0x191919),
    };
    for shape in list {
        match shape {
            Shape::Polygon { paint, stroke, at } => p.icon(center, ink(paint), None, |icon| {
                let points = || at.chunks_exact(2).map(|v| place(v[0], v[1]));
                if *stroke > 0.0 {
                    icon.stroke(stroke * k, Cap::Round, |path| trace(path, points()));
                } else {
                    icon.fill(|path| trace(path, points()));
                }
            }),
            Shape::Circle { paint, stroke, at: [x, y, r] } => {
                let (x, y) = place(*x, *y);
                let at = Point::new(center.x + x, center.y + y);
                if *stroke > 0.0 {
                    p.stroke_circle(at, r * k, stroke * k, ink(paint));
                } else {
                    p.fill_circle(at, r * k, ink(paint));
                }
            }
            Shape::RoundRect { paint, stroke, at: [x, y, w, h, r] } => {
                let (x, y) = place(*x, *y);
                let rect = Rect::new(center.x + x, center.y + y, w * k, h * k);
                if *stroke > 0.0 {
                    p.stroke_rounded(rect, r * k, stroke * k, ink(paint));
                } else {
                    p.fill_rounded(rect, r * k, ink(paint));
                }
            }
            Shape::Line { paint, stroke, at: [x1, y1, x2, y2] } => p.icon(center, ink(paint), None, |icon| {
                icon.stroke(stroke * k, Cap::Round, |path| {
                    let (from, to) = (place(*x1, *y1), place(*x2, *y2));
                    path.move_to(from.0, from.1);
                    path.line_to(to.0, to.1);
                });
            }),
        }
    }
}

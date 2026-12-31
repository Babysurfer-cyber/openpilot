//! 녹화 표시. 빨간 점과 REC. 점은 늘 켜져 있고 둘레의 빛만 천천히 숨 쉰다. 시각, 시동 대기, 이 브랜치의 차 그림이 함께 쓴다.
//! 켰지만 아직 적기 전에는 회색이다.

use core::f64::consts::TAU;

use scene::{Painter, Point, Rgba};

use crate::tokens::clock::{self, Tokens};
use crate::tokens::{font::weight, outline};
use crate::{Look, Ui, lerp};

const WORD: &str = "REC";

/// 글자 크기에서 대문자의 가운데 높이
const MIDDLE: f32 = 0.36;

pub(crate) fn width(ui: &Ui<'_>) -> f32 {
    let t = clock::get(ui.device);
    t.dot * 2.0 + t.dot_gap + ui.text_width(WORD, t.rec_size, weight::VALUE)
}

/// `at`은 왼쪽 끝과 글자 밑줄이다. `still`이면 빛도 가만히 있다.
pub(crate) fn draw(ui: &Ui<'_>, at: Point, still: bool, p: &mut Painter<'_>) {
    let t = clock::get(ui.device);
    let light = if still { t.glow_max } else { glow(ui.time, t) };
    draw_sized(ui, at, 1.0, (t.recording, t.rec_ink), light, p);
}

/// 크기가 `k`배인 표시를 `x` 가운데에 그린다. `y`는 글자 밑줄이다. `waiting`이면 그 색으로만 그리고 빛은 없다.
pub(crate) fn draw_centered(
    ui: &Ui<'_>,
    [x, y]: [f32; 2],
    k: f32,
    waiting: Option<Rgba>,
    p: &mut Painter<'_>,
) {
    let t = clock::get(ui.device);
    let (inks, light) = match waiting {
        Some(ink) => ((ink, ink), 0.0),
        None => ((t.recording, t.rec_ink), glow(ui.time, t)),
    };
    draw_sized(ui, Point::new(x - width(ui) * k / 2.0, y), k, inks, light, p);
}

fn draw_sized(ui: &Ui<'_>, at: Point, k: f32, inks: (Rgba, Rgba), light: f32, p: &mut Painter<'_>) {
    let t = clock::get(ui.device);
    let (dot, size) = (t.dot * k, t.rec_size * k);
    let center = Point::new(at.x + dot, at.y - size * MIDDLE);
    let reach = dot * t.glow_scale;
    if light > 0.0 {
        p.glow(center, reach, reach, inks.0, light);
    }
    p.fill_circle(center, dot + ui.outline_width(size), ui.outline_color(outline::ALPHA));
    p.fill_circle(center, dot, inks.0);
    ui.text(p, WORD, at.x + dot * 2.0 + t.dot_gap * k, at.y, Look::value(size, inks.1));
}

/// 지금 둘레 빛의 세기. 꺼지는 때가 없다.
fn glow(time: f64, t: &Tokens) -> f32 {
    let breath = 0.5 + 0.5 * (time / f64::from(t.glow_period) * TAU).cos();
    lerp(t.glow_min, t.glow_max, breath as f32)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_light_breathes_without_going_out() {
        let t = &clock::C3;
        assert!((glow(0.0, t) - t.glow_max).abs() < 1e-4);
        assert!((glow(f64::from(t.glow_period) / 2.0, t) - t.glow_min).abs() < 1e-4);
        assert!(t.glow_min > 0.2);
    }
}

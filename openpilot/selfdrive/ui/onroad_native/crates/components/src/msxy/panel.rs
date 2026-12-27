//! 왼쪽 아래 속도 판과 그 위의 신호 줄. `onroad/hud_renderer.py` `_draw_carrot_speed_panel`

use model::Hud;
use model::hud::{Assist, Naver, Remote};
use scene::{Cap, InkBounds, Painter, Point, Rect, Rgba};

use super::{AMBER, BLUE, DARK, DIM, EDGE, GREEN, INK, RED, SUB, lamp, light_color, plate};
use crate::tokens::font::weight;
use crate::tokens::{color, speed_limit};
use crate::{FittedNumber, Look, Ui};

pub(super) fn draw(ui: &Ui<'_>, hud: &Hud, p: &mut Painter<'_>) {
    let rect = Rect::new(EDGE + 18.0, ui.height() - EDGE - 318.0, 480.0, 300.0);
    plate(p, rect, 34.0);
    let (x, y) = (rect.x, rect.y);
    let bar = Rect::new(x, y - 80.0, 480.0, 68.0);
    if let Some(naver) = &hud.naver {
        draw_naver(ui, naver, bar, p);
    } else if let Some((text, tone)) = &hud.overtake {
        draw_pill(ui, text, [AMBER, GREEN, BLUE][usize::from(*tone).min(2)], bar, p);
    }
    draw_set_speed(ui, hud, x, y, p);
    draw_light(hud, Rect::new(x + 396.0, y + 20.0, 62.0, 128.0), p);
    p.fill_rounded(Rect::new(x + 24.0, y + 166.0, rect.w - 48.0, 2.0), 1.0, INK.alpha(0.15));

    let row = y + 246.0;
    draw_mode(ui, hud, x + 76.0, row, p);
    draw_limit(ui, hud, Point::new(x + 200.0, y + 233.0), p);
    draw_link(ui, hud, x + 318.0, row, p);
    for i in 0..4 {
        let cell = Rect::new(x + 388.0, row + 11.0 - f32::from(i) * 19.0, 70.0, 14.0);
        p.fill_rounded(cell, 6.0, if i < hud.gap { ui.drive.color() } else { DIM.alpha(0.40) });
    }
    if let Some(assist) = &hud.assist {
        draw_assist(ui, assist, Point::new(rect.right() + 52.0, y + 214.0), p);
    }
}

fn draw_set_speed(ui: &Ui<'_>, hud: &Hud, x: f32, y: f32, p: &mut Painter<'_>) {
    if !hud.cruise.hidden {
        // 바뀐 순간 커지되 옆의 속도 제한 까닭을 덮지 않는다.
        let size =
            if hud.cruise.text.len() > 2 { 126.0 } else { 152.0 } * (1.0 + hud.cruise.pump * 7.0 / 110.0);
        let size = size * (250.0 / ui.number_width(&hud.cruise.text, size, weight::VALUE).max(1.0)).min(1.0);
        let look = Look::value(size, ui.drive.color()).tracking(-3.0).centered().plain();
        ui.number(p, &hud.cruise.text, x + 142.0, y + 142.0, look);
    }
    if let Some((name, speed)) = &hud.source {
        ui.text(p, name, x + 328.0, y + 72.0, Look::text(34.0, AMBER).within(130.0).centered().plain());
        // 세 자리는 설정속도와 신호등 사이에 들어가게 줄인다.
        let size = 66.0 * (114.0 / ui.number_width(speed, 66.0, weight::VALUE).max(1.0)).min(1.0);
        ui.number(p, speed, x + 328.0, y + 142.0, Look::value(size, AMBER).centered().plain());
    }
}

/// 빨강과 초록 두 등. 꺼진 등도 흐리게 남긴다.
fn draw_light(hud: &Hud, body: Rect, p: &mut Painter<'_>) {
    p.fill_rounded(body, 33.0, color::lens::BODY.alpha(0.82));
    p.stroke_rounded(body, 33.0, 2.0, INK.alpha(0.18));
    let r = if hud.light.app { 25.0 } else { 22.0 };
    lamp(p, Point::new(body.center().x, body.y + 34.0), r, RED, hud.light.red);
    lamp(p, Point::new(body.center().x, body.y + 94.0), r, GREEN, hud.light.green);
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
        _ => [BLUE.dim(0.86), INK],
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
        3 => draw_chip(ui, "APN", x, y, [BLUE.dim(0.86), INK], p),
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

/// 신호 보조. 바깥 고리는 판단에 쓴 신호, 안쪽 고리는 지금 본 신호, 가운데 점은 하려는 일이다.
fn draw_assist(ui: &Ui<'_>, assist: &Assist, at: Point, p: &mut Painter<'_>) {
    p.fill_circle(at, 30.0, color::SURFACE.alpha(0.72));
    let ring = light_color(assist.ring);
    p.stroke_circle(at, 28.0, 4.0, if assist.dimmed { ring.dim(0.55) } else { ring });
    if assist.paused {
        for side in [-1.0, 1.0] {
            p.fill_rounded(Rect::new(at.x + side * 7.0 - 2.5, at.y - 12.0, 5.0, 24.0), 2.5, DIM);
        }
    } else {
        if let Some(inner) = assist.inner {
            p.stroke_circle(at, 15.0, 4.0, light_color(inner));
        }
        if assist.dot > 0 {
            p.fill_circle(at, 6.5, light_color(assist.dot));
        }
    }
    ui.text(p, &assist.label, at.x, at.y + 56.0, Look::text(23.0, INK).centered());
    let ink = if assist.eligible { SUB } else { DIM };
    ui.text(p, &assist.text, at.x, at.y + 80.0, Look::text(19.0, ink).centered());
}

/// 자동 추월 문구.
fn draw_pill(ui: &Ui<'_>, text: &str, ink: Rgba, rect: Rect, p: &mut Painter<'_>) {
    plate(p, rect, 34.0);
    let size = 40.0 * (380.0 / ui.text_width(text, 40.0, weight::VALUE).max(1.0)).min(1.0);
    let left = rect.center().x - (ui.text_width(text, size, weight::VALUE) + 34.0) / 2.0;
    lamp(p, Point::new(left + 8.0, rect.center().y), 8.0, ink, true);
    ui.text(p, text, left + 34.0, rect.center().y + size * 0.36, Look::value(size, ink).plain());
}

/// 내비 앱이 알려 준 신호등. 빨강 · 노랑 · 좌회전 · 직진과 남은 초다.
fn draw_naver(ui: &Ui<'_>, naver: &Naver, rect: Rect, p: &mut Painter<'_>) {
    plate(p, rect, 34.0);
    let y = rect.center().y;
    for (i, ink) in [RED, AMBER, GREEN, GREEN].into_iter().enumerate() {
        let (at, on) = (Point::new(rect.x + 44.0 + i as f32 * 68.0, y), naver.lamps[i]);
        if i != 2 {
            lamp(p, at, 20.0, ink, on);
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

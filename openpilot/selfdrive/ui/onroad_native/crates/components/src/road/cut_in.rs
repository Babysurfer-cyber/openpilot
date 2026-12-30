//! 옆에서 내 길로 끼어드는 차. 그 차를 노란 모서리로 감싸고 발밑에서 바닥으로 파동을 퍼뜨린다.
//! 내 길에는 들어올 자리에 선을 긋고 그 앞을 노랗게 물들인다.
//!
//! 레이더가 본 차에만 테두리와 파동이 붙는다. 모델만 본 차는 어디 있는지 몰라 내 길의 표시만 낸다.
//! 네 변이 다 이어진 앞차 박스와 헷갈리지 않게 모서리만 남긴다. 앞차가 되면 박스에 자리를 넘긴다.

use core::f32::consts::{FRAC_PI_2, TAU};

use arrayvec::ArrayVec;
use model::CutIn;
use scene::{At, Painter, Point, Rgba, Ribbon, StrokeStyle};

use super::RoadScene;
use super::curve_wall::{HALF, smooth};
use super::lead_place::{LeadPlace, beside};
use crate::tokens::cut_in::COMMON as T;
use crate::tokens::{blindspot, lead_box};
use crate::{Stay, Ui, lerp, share};

/// 켜진 첫 화면부터 조금은 보이게(초)
const HEAD_START: f32 = 0.05;

/// 노란 선의 색.
fn bright() -> Rgba {
    T.color.mix(T.light, T.light_mix)
}

/// 선 위의 점과 바깥 방향.
#[derive(Clone, Copy, Debug)]
struct Spine {
    at: Point,
    out: Point,
}

/// 빛을 안팎으로 네 칸씩 나눈다
const GLOW_SIDE: usize = 4;
const GLOW_COLUMNS: usize = GLOW_SIDE * 2 + 1;
const CORNER_STEPS: usize = 8;
const MAX_SPINES: usize = CORNER_STEPS + 3;

/// 둘레로 빛이 번지는 선. `reach`는 안쪽과 바깥쪽으로 번지는 폭이다.
fn glowing(line: &[Spine], width: f32, reach: [f32; 2], k: f32, p: &mut Painter<'_>) {
    let [Some(first), Some(last)] = [line.first(), line.last()] else { return };
    let [inner, outer] = reach;
    let from = |column: usize| {
        (column as f32 / GLOW_SIDE as f32 - 1.0) * if column < GLOW_SIDE { inner } else { outer }
    };
    let columns: [f32; GLOW_COLUMNS] = core::array::from_fn(|i| (from(i) + inner) / (inner + outer));
    let light: [Rgba; GLOW_COLUMNS] = core::array::from_fn(|i| {
        let far = (i as f32 / GLOW_SIDE as f32 - 1.0).abs();
        T.color.alpha(T.glow_alpha * smooth(1.0 - far) * k)
    });
    // 양 끝 밖으로 한 줄씩 더 두어 빛이 둥글게 사라진다.
    let past = |end: &Spine, before: &Spine| {
        let along = (end.at - before.at).unit().unwrap_or_default();
        Spine { at: end.at + along * outer.min(inner), ..*end }
    };
    let ends = [past(first, &line[1.min(line.len() - 1)]), past(last, &line[line.len().saturating_sub(2)])];
    let rows: ArrayVec<[Point; 2], { MAX_SPINES + 2 }> = core::iter::once(&ends[0])
        .chain(line)
        .chain(&ends[1..])
        .map(|spine| [spine.at - spine.out * inner, spine.at + spine.out * outer])
        .collect();
    let past_end = rows.len() - 1;
    let ribbon = Ribbon::new(&rows).columns(&columns).sides(false, false).ends(false, false);
    p.ribbon(
        ribbon,
        |At { row, column, .. }| {
            if row == 0 || row == past_end { light[column].alpha(0.0) } else { light[column] }
        },
    );
    let points: ArrayVec<Point, MAX_SPINES> = line.iter().map(|spine| spine.at).collect();
    p.stroke(&points, StrokeStyle::round(width), |_| bright().alpha(k));
}

/// 차를 감싼 네 모서리. 선 굵기는 앞차 박스와 같은 자를 쓴다. `grip`만큼 바깥에서 조여 든다.
fn corners(place: &LeadPlace, grip: f32, k: f32, p: &mut Painter<'_>) {
    let grown = share(place.half, lead_box::C3.min_half, lead_box::c3::NEAR_HALF);
    let width = lerp(lead_box::c3::FAR_STROKE, blindspot::C3.line, grown);
    let rect = place.rect();
    let (left, right) = (rect.x - grip, rect.right() + grip);
    let (top, bottom) = (rect.y - grip, rect.bottom() + grip * 0.4);
    let (w, h) = (right - left, bottom - top);
    let radius = (w * T.corner).clamp(14.0, lead_box::c3::NEAR_RADIUS);
    // 모서리 안쪽의 빛은 휜 가운데를 넘지 않아야 겹치지 않는다.
    let reach = lerp(20.0, 32.0, grown);
    let reach = [reach.min(radius * 0.9), reach];
    for (x, right) in [(left, 1.0), (right, -1.0)] {
        for (y, down) in [(top, 1.0), (bottom, -1.0)] {
            let mut line = ArrayVec::<Spine, MAX_SPINES>::new();
            line.push(Spine { at: Point::new(x + right * w * T.leg_x, y), out: Point::new(0.0, -down) });
            line.extend((0..=CORNER_STEPS).map(|i| {
                let (sin, cos) = (i as f32 / CORNER_STEPS as f32 * FRAC_PI_2).sin_cos();
                Spine {
                    at: Point::new(x + right * radius * (1.0 - sin), y + down * radius * (1.0 - cos)),
                    out: Point::new(-right * sin, -down * cos),
                }
            }));
            line.push(Spine { at: Point::new(x, y + down * h * T.leg_y), out: Point::new(-right, 0.0) });
            glowing(&line, width, reach, k, p);
        }
    }
}

const RINGS: usize = 3;
const RING_ROWS: usize = 29;
/// 파동 선의 폭 안 자리와 진하기. 가운데가 선이고 둘레는 빛이다
const RING_COLUMNS: [f32; 8] = [0.0, 0.24, 0.37, 0.40, 0.60, 0.63, 0.76, 1.0];
const RING_INK: [f32; 8] = [0.0, 0.22, 0.42, 1.0, 1.0, 0.42, 0.22, 0.0];
/// 선 굵기 대비 빛까지의 폭
const RING_WIDE: f32 = 4.6;
/// 파동을 그리는 각도. 뒤쪽 반은 차에 가려 그리지 않는다
const RING_ARC: [f32; 2] = [-0.28, 2.75];

/// 차 발밑에서 바닥으로 퍼지는 파동. 내 길 쪽이 밝아 어디로 들어오는지 보인다.
/// `mine`은 그 거리에서 내 길의 먼 쪽 끝이 화면에서 놓인 자리다.
fn ripples(place: &LeadPlace, from_right: bool, mine: f32, age: f32, k: f32, p: &mut Painter<'_>) {
    let way = if from_right { -1.0 } else { 1.0 };
    let w = place.half * 2.0;
    let center = Point::new(place.x, place.y - w * 0.03);
    let far = ((mine - center.x) * way).max(w * 0.75);
    let width = (w * T.ripple_line).clamp(T.ripple_min, T.ripple_max);
    for ring in 0..RINGS {
        let turns = age / T.ripple - ring as f32 / RINGS as f32;
        if turns < 0.0 {
            continue;
        }
        let u = turns.fract();
        let rx = lerp(w * 0.34, far, 1.0 - (1.0 - u).powf(1.7));
        let ry = rx * T.ripple_flat;
        let seen = k * smooth(u / 0.10) * (1.0 - smooth((u - 0.35) / 0.65));
        let half = width * lerp(1.0, 0.6, u) * RING_WIDE / 2.0;
        let mut rows = ArrayVec::<[Point; 2], RING_ROWS>::new();
        let mut inks = ArrayVec::<f32, RING_ROWS>::new();
        for i in 0..RING_ROWS {
            let last = (RING_ROWS - 1) as f32;
            let (sin, cos) = lerp(RING_ARC[0], RING_ARC[1], i as f32 / last).sin_cos();
            let at = Point::new(center.x + way * rx * cos, center.y + ry * sin);
            let out = Point::new(way * cos * ry, sin * rx).unit().unwrap_or_default();
            // 바닥에 누운 선이라 앞쪽은 얇다.
            let half = half * lerp(0.62, 1.0, sin.abs() * 0.4 + cos.abs() * 0.6);
            rows.push([at - out * half, at + out * half]);
            let ends = smooth(i as f32 / 4.0) * smooth((last - i as f32) / 6.0);
            inks.push(seen * lerp(0.22, 1.0, smooth(0.5 + 0.55 * cos)) * ends);
        }
        let ribbon = Ribbon::new(&rows).columns(&RING_COLUMNS).sides(false, false).ends(false, false);
        p.ribbon(ribbon, |At { row, column, .. }| {
            let core = RING_INK[column] >= 1.0;
            let ink = if core { T.color.mix(T.light, 0.45) } else { T.color };
            ink.alpha(inks[row] * RING_INK[column])
        });
    }
    p.glow(center, w * 0.60, w * 0.12, T.color, 0.45 * k);
}

const PATH_ROWS: usize = 24;

/// 내 길에서 차가 들어올 자리. 앞을 노랗게 물들이고 자리에 선을 긋는다.
/// 차를 감싸지 못했으면(`known`이 0) 들어오는 쪽만 진하게 물들여 어느 쪽인지 알린다.
fn landing(
    cut_in: CutIn,
    age: f32,
    known: f32,
    breath: f32,
    at: impl Fn(f32, f32) -> Option<Point>,
    p: &mut Painter<'_>,
) {
    let d = cut_in.distance;
    let long = (d * 0.62).clamp(4.0, 22.0);
    let grown = smooth(age / T.grow);
    let along = |i: usize| i as f32 / (PATH_ROWS - 1) as f32;
    // 화면 밖의 줄은 건너뛰므로 진하기를 줄과 함께 든다.
    let band = |left: f32, right: f32| -> (ArrayVec<[Point; 2], PATH_ROWS>, ArrayVec<f32, PATH_ROWS>) {
        let row = |i: usize| {
            let x = d - long * (1.0 - along(i));
            Some(([at(x, left)?, at(x, right)?], along(i).powf(1.6) * grown))
        };
        (0..PATH_ROWS).filter_map(row).unzip()
    };
    let side = |right: bool| if right == cut_in.from_right { 1.0 } else { lerp(T.path_far, 1.0, known) };
    let sides = [side(false), side(true)];
    let (rows, seen) = band(-HALF, HALF);
    p.ribbon(Ribbon::new(&rows).ends(false, false), |At { row, column, .. }| {
        T.color.alpha(T.path_alpha * breath * seen[row] * sides[column])
    });
    for (edge, strong) in [-HALF, HALF].into_iter().zip(sides) {
        let (rows, seen) = band(edge - T.rail_half, edge + T.rail_half);
        p.even_ribbon(Ribbon::new(&rows).ends(false, false), |row| bright().alpha(seen[row] * strong));
    }
    let (Some(left), Some(right)) = (at(d, -HALF * grown), at(d, HALF * grown)) else { return };
    let w = (right.x - left.x).abs();
    let up = Point::new(0.0, -1.0);
    let line = [Spine { at: left, out: up }, Spine { at: right, out: up }];
    let reach = (w * 0.06).clamp(14.0, 30.0);
    glowing(&line, (w * 0.04).clamp(T.line_far, T.line), [reach; 2], 1.0, p);
}

/// 켜진 뒤 지난 시간까지 기억한다.
#[derive(Debug, Default)]
struct Lit {
    stay: Stay<CutIn>,
    on: bool,
    since: f64,
}

impl Lit {
    /// 그릴 것과 켜진 뒤 지난 시간(초), 보이는 정도.
    fn follow(&mut self, ui: &Ui<'_>, now: Option<CutIn>) -> Option<(CutIn, f32, f32)> {
        let Some((&cut_in, shown)) = self.stay.follow(ui, now) else {
            self.on = false;
            return None;
        };
        if shown.on && !self.on {
            // 처음부터 있었으면 이미 다 나타나 있다.
            self.since = if shown.k >= 1.0 { ui.time - 60.0 } else { ui.time };
        }
        self.on = shown.on;
        let age = (ui.time - self.since).max(0.0) as f32 + HEAD_START;
        Some((cut_in, age, shown.presence()))
    }
}

#[derive(Debug, Default)]
pub struct CutInPath {
    /// 내 길의 표시
    path: Lit,
    /// 레이더가 본 차의 테두리와 파동
    car: Lit,
}

impl CutInPath {
    pub fn draw(&mut self, ui: &Ui<'_>, scene: &RoadScene<'_>, p: &mut Painter<'_>) {
        let now = scene.road.cut_in;
        let car = self.car.follow(ui, now.filter(|cut_in| cut_in.lateral.is_some()));
        let path = self.path.follow(ui, now);
        if scene.road.path.len() < 2 {
            return;
        }
        let at = |x: f32, side: f32| scene.on_path(x, side, 0.0);
        if let Some((cut_in, age, k)) = path {
            let known = car.map_or(0.0, |(.., k)| k);
            let breath = if ui.calm { 1.0 } else { 0.86 + 0.14 * (age / T.pulse * TAU).cos() };
            landing(cut_in, age, known, breath, at, &mut p.faded(k));
        }
        let Some((cut_in, age, k)) = car else { return };
        let place = cut_in.lateral.and_then(|lateral| beside(ui, scene, cut_in.distance, lateral));
        let mine = if cut_in.from_right { -1.0 } else { 1.0 } * (HALF + 0.25);
        let (Some(place), Some(mine)) = (place, at(cut_in.distance, mine)) else { return };
        // 전체 화면 경고 중에는 퍼지다 만 모양으로 멈춰 있다.
        let spread = if ui.calm { T.ripple * 1.25 } else { age };
        ripples(&place, cut_in.from_right, mine.x, spread, k, p);
        let grip = if ui.calm { 0.0 } else { (1.0 - (age / T.grip_time).min(1.0)).powi(3) * T.grip };
        corners(&place, grip * place.half * 2.0, k * smooth(age / 0.15), p);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use scene::{Item, Scene, Vertex};

    const PLACE: LeadPlace = LeadPlace { x: 1400.0, y: 700.0, half: 120.0, top: 520.0 };

    /// 곧게 뻗은 길을 1.2 m 높이에서 본 자리.
    fn at(x: f32, side: f32) -> Option<Point> {
        Some(Point::new(1000.0 + side * 1400.0 / x, 400.0 + 1680.0 / x))
    }

    fn drawn(paint: impl FnOnce(&mut Painter<'_>)) -> (Vec<Vertex>, Vec<Item>) {
        let mut scene = Scene::default();
        scene.begin(2160.0, 1080.0, Rgba::default());
        paint(&mut Painter::new(&mut scene));
        (scene.vertices.clone(), scene.items.clone())
    }

    /// 화면의 왼쪽과 오른쪽에 놓인 빛의 양.
    fn weight(vertices: &[Vertex], middle: f32) -> [f32; 2] {
        vertices.iter().fold([0.0; 2], |mut sum, vertex| {
            sum[usize::from(vertex.x > middle)] += f32::from(vertex.color[3]);
            sum
        })
    }

    #[test]
    fn the_ripples_run_toward_my_path() {
        for (from_right, mine) in [(true, 1000.0), (false, 1800.0)] {
            let (vertices, _) = drawn(|p| ripples(&PLACE, from_right, mine, 1.0, 1.0, p));
            let [left, right] = weight(&vertices, PLACE.x);
            assert_eq!(left > right * 1.5, from_right, "{left} {right}");
            assert_eq!(right > left * 1.5, !from_right, "{left} {right}");
        }
    }

    #[test]
    fn a_ripple_grows_and_fades_away() {
        let ring = |age: f32| drawn(|p| ripples(&PLACE, true, 1000.0, age, 1.0, p)).0;
        let left = |vertices: &[Vertex]| vertices.iter().map(|v| v.x).fold(f32::INFINITY, f32::min);
        // 첫 파동 하나만 있는 때
        let (young, old) = (ring(0.1), ring(0.4));
        assert_eq!(young.len(), old.len());
        assert!(left(&old) < left(&young) - 50.0);
        let ink = |vertices: &[Vertex]| weight(vertices, 0.0)[1];
        assert!(ink(&ring(0.4)) > ink(&ring(0.01)) * 2.0);
    }

    #[test]
    fn an_unseen_car_tells_only_its_side() {
        for (from_right, brighter) in [(true, 1), (false, 0)] {
            let cut_in = CutIn { from_right, distance: 25.0, lateral: None };
            let paint = |known: f32| weight(&drawn(|p| landing(cut_in, 1.0, known, 1.0, at, p)).0, 1000.0);
            let (guess, seen) = (paint(0.0), paint(1.0));
            assert!(guess[brighter] > guess[1 - brighter] * 1.3, "{guess:?}");
            assert!((seen[0] / seen[1] - 1.0).abs() < 0.1, "{seen:?}");
        }
    }

    #[test]
    fn it_stays_light_to_draw() {
        let (frame, _) = drawn(|p| corners(&PLACE, 0.0, 1.0, p));
        let (rings, _) = drawn(|p| ripples(&PLACE, true, 1000.0, 3.0, 1.0, p));
        let cut_in = CutIn { from_right: true, distance: 25.0, lateral: Some(-2.0) };
        let (path, _) = drawn(|p| landing(cut_in, 1.0, 1.0, 1.0, at, p));
        let all = frame.len() + rings.len() + path.len();
        assert!(all < 2500, "{} {} {}", frame.len(), rings.len(), path.len());
    }
}

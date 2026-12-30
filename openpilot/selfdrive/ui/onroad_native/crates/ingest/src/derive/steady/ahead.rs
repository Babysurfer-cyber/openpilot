//! 앞길에서 몸이 쏠릴 커브와 끼어들 차.

use model::{Curve, CutIn, Lead};

use super::lead::RADAR_TO_CAMERA;
use super::line::lateral_at;
use crate::decode::Lean;
use crate::derive::{Frame, road};

/// 앞으로 몇 m 까지 보나. [`Curve::lateral`]의 자리 수와 같다.
const CELLS: usize = 80;
/// 같은 자리를 다시 볼 때 새 값을 믿는 몫.
const LEARN: f32 = 0.12;

/// 달린 거리 1 m 칸마다의 쏠림. 도로에 붙은 값이라 달려도 자리가 바뀌지 않는다.
#[derive(Debug)]
pub(super) struct Bends {
    /// 오래 달려도 칸이 흔들리지 않게 배정밀도로 더한다
    travelled: f64,
    /// 칸 번호를 `CELLS`로 나눈 나머지 자리에 둔다. 아직 모르는 칸은 비어 있다
    cells: [Option<f32>; CELLS],
}

impl Default for Bends {
    fn default() -> Self {
        Self { travelled: 0.0, cells: [None; CELLS] }
    }
}

impl Bends {
    /// `moved`만큼 더 나아간 자리와 그 자리의 칸.
    fn place(&self, moved: f32) -> (f32, usize) {
        let travelled = (self.travelled + f64::from(moved)) as f32;
        (travelled, travelled as usize)
    }

    /// 나아가며 지나친 칸을 비운다. 그 자리는 80 m 앞의 새 칸이 된다.
    pub fn advance(&mut self, meters: f32) {
        let (_, before) = self.place(0.0);
        self.travelled += f64::from(meters);
        let (_, now) = self.place(0.0);
        for cell in (before..now).take(CELLS) {
            self.cells[cell % CELLS] = None;
        }
    }

    pub fn learn(&mut self, leans: &[Lean]) {
        let [_, .., last] = leans else { return };
        let (travelled, first) = self.place(0.0);
        let mut at = 1;
        for cell in first..first + CELLS {
            let x = cell as f32 - travelled;
            if x > last.x {
                break;
            }
            while at + 1 < leans.len() && leans[at].x < x {
                at += 1;
            }
            let (a, b) = (leans[at - 1], leans[at]);
            let share = ((x - a.x) / (b.x - a.x).max(0.01)).clamp(0.0, 1.0);
            let seen = a.lateral + (b.lateral - a.lateral) * share;
            let known = &mut self.cells[cell % CELLS];
            *known = Some(known.map_or(seen, |known| known + (seen - known) * LEARN));
        }
    }

    pub fn fill(&self, out: &mut Curve, moved: f32) {
        let (travelled, first) = self.place(moved);
        let end = self.place(0.0).1 + CELLS;
        out.travelled = travelled;
        out.lateral.clear();
        if self.cells.iter().all(Option::is_none) {
            return;
        }
        let read = |cell: usize| self.cells[cell % CELLS].filter(|_| cell < end).unwrap_or(0.0);
        out.lateral.extend((first..first + CELLS).map(read));
    }
}

/// 켜고 끄기 전에 이어져야 하는 시간(초).
const APPEAR: f32 = 0.1;
const VANISH: f32 = 0.3;
/// 한 번 켜지면 이만큼은 보여준다(초). 레이더의 확인은 차가 앞차가 되면 바로 끝나 읽기 전에 사라졌다.
const SHORTEST: f32 = 1.0;
/// 내 길 가운데에서 이만큼은 떨어져 있어야 옆에서 들어오는 차다(m).
const ASIDE: f32 = 0.5;
/// 프레임 간격이 조금 짧아도 한 장 더 기다리지 않는다.
const SLACK: f32 = 0.02;
/// 새 자리를 믿는 몫. 모델이 본 거리는 떨리고, 레이더가 본 차에는 테두리가 붙어 있어야 한다.
const TRUST_MODEL: f32 = 0.06;
const TRUST_RADAR: f32 = 0.25;
/// 앞뒤와 좌우로 이만큼 안에 있으면 같은 차다(m).
const SAME_CAR: [f32; 2] = [4.0, 1.5];

/// 끼어들기 예고를 깜박이지 않게 켜고 끈다.
#[derive(Debug, Default)]
pub(super) struct Merge {
    last: Option<CutIn>,
    on: bool,
    /// 지금과 다른 상태가 이어진 시간(초)
    run: f32,
    /// 켜진 뒤 지난 시간(초)
    lit: f32,
    /// 레이더가 마지막으로 확인한 뒤 지난 시간(초)
    unseen: f32,
}

impl Merge {
    pub fn shown(&self) -> Option<CutIn> {
        self.last.filter(|_| self.on)
    }

    /// `lead`는 지금 앞차다.
    pub fn follow(&mut self, now: Option<CutIn>, lead: Option<Lead>, seconds: f32) {
        self.unseen = if now.is_some_and(|now| now.lateral.is_some()) { 0.0 } else { self.unseen + seconds };
        // 지난번 끼어들기의 자리를 이어받지 않는다.
        let last = self.last.filter(|_| self.on || self.run > 0.0);
        self.last = match (last, now) {
            (Some(last), Some(now)) if last.from_right == now.from_right => Some(self.join(last, now)),
            (Some(last), None) => Some(self.leave(last, lead)),
            (_, now) => now,
        };
        self.run = if now.is_some() == self.on { 0.0 } else { self.run + seconds };
        self.lit = if self.on { self.lit + seconds } else { 0.0 };
        let wait = if self.on { VANISH } else { APPEAR };
        if self.run >= wait - SLACK && (!self.on || self.lit >= SHORTEST - SLACK) {
            self.on = !self.on;
            self.run = 0.0;
        }
    }

    /// 레이더가 잠깐 놓친 것은 넘긴다.
    fn held(&self) -> bool {
        self.unseen < VANISH - SLACK
    }

    fn join(&self, last: CutIn, now: CutIn) -> CutIn {
        match now.lateral {
            Some(lateral) if last.lateral.is_some() && same_car(&last, now.distance, lateral) => CutIn {
                distance: toward(last.distance, now.distance, TRUST_RADAR),
                lateral: last.lateral.map(|before| toward(before, lateral, TRUST_RADAR)),
                ..now
            },
            // 다른 차이거나 이제 막 확인했다. 그 차의 자리에서 시작한다.
            Some(_) => now,
            None if last.lateral.is_some() && self.held() => last,
            None => CutIn { distance: toward(last.distance, now.distance, TRUST_MODEL), ..now },
        }
    }

    /// 더는 끼어드는 차가 아니다. 앞차가 되었으면 테두리는 앞차 박스에 넘기고 내 길의 표시만 그 차를 따른다.
    fn leave(&self, last: CutIn, lead: Option<Lead>) -> CutIn {
        match lead.filter(|lead| same_car(&last, lead.distance, lead.lateral)) {
            Some(lead) => {
                let distance = toward(last.distance, lead.distance, TRUST_RADAR);
                CutIn { distance, lateral: None, ..last }
            }
            None => CutIn { lateral: last.lateral.filter(|_| self.held()), ..last },
        }
    }
}

/// 옆 자리를 모르면 거리만 본다.
fn same_car(last: &CutIn, distance: f32, lateral: f32) -> bool {
    let [far, aside] = SAME_CAR;
    (distance - last.distance).abs() < far
        && last.lateral.is_none_or(|before| (lateral - before).abs() < aside)
}

fn toward(from: f32, to: f32, share: f32) -> f32 {
    from + (to - from) * share
}

/// 내 길로 들어오는 차. 레이더가 확인한 차가 먼저고, 없으면 모델이 곧 앞차가 된다고 본 차다.
///
/// 내가 차선을 옮기면 들어갈 차로의 차가 곧 앞차가 된다. 그 차가 끼어드는 것이 아니라 알리지 않는다.
pub(super) fn cut_in(frame: &Frame) -> Option<CutIn> {
    let car = &frame.msg.car;
    if car.v_ego < 4.0 || frame.msg.model.moving_lanes {
        return None;
    }
    let blinker = car.blinker;
    let entering = |cut_in: &CutIn| blinker.left != blinker.right && blinker.right == cut_in.from_right;
    confirmed(frame).or_else(|| foreseen(frame)).filter(|cut_in| !entering(cut_in))
}

/// `radarState.leadsCutIn`. 이미 앞차로 잡은 차는 다 들어온 차라 알리지 않는다.
fn confirmed(frame: &Frame) -> Option<CutIn> {
    let car = road::radar_lead(frame, frame.msg.radar.cut_in.as_ref()?)?;
    // 레이더의 자리는 왼쪽이 양수다.
    let aside = -car.lateral - lateral_at(&frame.msg.model.path, car.distance + RADAR_TO_CAMERA)?;
    let entering = aside.abs() > ASIDE && ahead_of_lead(frame, car.distance);
    entering.then_some(CutIn { from_right: aside > 0.0, distance: car.distance, lateral: Some(car.lateral) })
}

/// 지금은 앞차가 아닌데 2초 뒤에는 앞차일 차. 앞차보다 확실히 가까이 들어올 차도 알린다.
///
/// 옆차가 어디 있는지는 모른다. 앞차가 있으면 모델이 앞차와 옆차의 가운데를 주므로 쪽과 거리만 쓴다.
fn foreseen(frame: &Frame) -> Option<CutIn> {
    let model = &frame.msg.model;
    let [now, soon] = model.leads;
    let (now, soon) = (now?, soon?);
    let distance = soon.x - RADAR_TO_CAMERA;
    let aside = soon.y - lateral_at(&model.path, soon.x)?;
    let sure = distance < 45.0 && soon.x_std < 16.0 && aside.abs() > ASIDE;
    let enters = (now.probability < 0.5 && soon.probability > 0.5)
        || (ahead_of_lead(frame, distance) && soon.probability > 0.8);
    (sure && enters).then_some(CutIn { from_right: aside > 0.0, distance, lateral: None })
}

/// 지금 앞차.
pub(super) fn lead(frame: &Frame) -> Option<Lead> {
    road::radar_lead(frame, &frame.msg.radar.lead_one)
}

/// 앞차가 없거나 앞차보다 확실히 가깝다.
fn ahead_of_lead(frame: &Frame, distance: f32) -> bool {
    lead(frame).is_none_or(|lead| lead.distance - distance > 3.5)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn curve(bends: &Bends, moved: f32) -> Curve {
        let mut out = Curve::default();
        bends.fill(&mut out, moved);
        out
    }

    #[test]
    fn a_bend_stays_on_the_road() {
        let mut bends = Bends::default();
        assert!(curve(&bends, 0.0).lateral.is_empty());
        // 출발한 자리에서 50 m 앞부터 오른쪽으로 굽은 길
        for travelled in 0..30 {
            let leans = (0..33).map(|i| i as f32 * 2.0).map(|x| {
                let lateral = if x + travelled as f32 >= 50.0 { 2.0 } else { 0.0 };
                Lean { x, lateral }
            });
            bends.learn(&leans.collect::<Vec<_>>());
            let curve = curve(&bends, 0.0);
            assert_eq!((curve.travelled, curve.lateral.len()), (travelled as f32, 80));
            let at = |cell: usize| curve.lateral[cell - travelled];
            assert!(at(47) < 0.01 && at(52) > 1.99, "{travelled}");
            assert_eq!(curve.lateral[70], 0.0, "보지 못한 곳은 0 이다");
            bends.advance(1.0);
        }
        // 화면의 장면이 더 나아갔으면 칸도 그만큼 옮긴다.
        let (now, later) = (curve(&bends, 0.0), curve(&bends, 1.5));
        assert_eq!(later.travelled, now.travelled + 1.5);
        assert_eq!(later.lateral[..79], now.lateral[1..]);
        bends.advance(500.0);
        assert!(curve(&bends, 0.0).lateral.is_empty());
    }

    #[test]
    fn new_values_are_learned_slowly() {
        let lean = |lateral| [Lean { x: 0.0, lateral }, Lean { x: 40.0, lateral }];
        let mut bends = Bends::default();
        bends.learn(&lean(1.0));
        bends.learn(&lean(2.0));
        assert!((curve(&bends, 0.0).lateral[10] - 1.12).abs() < 0.001);
        bends.learn(&[]);
        assert!((curve(&bends, 0.0).lateral[10] - 1.12).abs() < 0.001);
    }

    /// 모델만 본 차. `lateral`이 있으면 레이더도 본 차다.
    fn car(distance: f32, lateral: Option<f32>) -> Option<CutIn> {
        Some(CutIn { from_right: false, distance, lateral })
    }

    #[test]
    fn a_merge_waits_before_it_changes() {
        let car = |distance| car(distance, None);
        let mut merge = Merge::default();
        merge.follow(car(30.0), None, 0.05);
        assert_eq!(merge.shown(), None);
        merge.follow(None, None, 0.05);
        merge.follow(car(30.0), None, 0.05);
        assert_eq!(merge.shown(), None, "한 장짜리는 켜지 않는다");
        merge.follow(car(20.0), None, 0.05);
        assert!((merge.shown().unwrap().distance - 29.4).abs() < 0.001);
        // 켜지면 1초는 보이고, 그 뒤로는 0.3초를 기다려 끈다.
        for _ in 0..19 {
            merge.follow(None, None, 0.05);
            assert!(merge.shown().is_some());
        }
        merge.follow(None, None, 0.05);
        assert_eq!(merge.shown(), None);
        (0..30).for_each(|_| merge.follow(car(20.0), None, 0.05));
        for _ in 0..5 {
            merge.follow(None, None, 0.05);
            assert!(merge.shown().is_some());
        }
        merge.follow(None, None, 0.05);
        assert_eq!(merge.shown(), None);
        merge.follow(car(10.0), None, 0.05);
        merge.follow(car(10.0), None, 0.05);
        assert_eq!(merge.shown(), car(10.0), "앞의 끼어들기와 섞이지 않는다");
    }

    /// 켜진 뒤 여러 장을 이어 본 것.
    fn after(cars: &[Option<CutIn>], lead: Option<Lead>) -> CutIn {
        let mut merge = Merge::default();
        (0..10).for_each(|_| merge.follow(car(20.0, Some(2.0)), None, 0.05));
        cars.iter().for_each(|&now| merge.follow(now, lead, 0.05));
        merge.shown().unwrap()
    }

    #[test]
    fn the_mark_stays_on_the_car_the_radar_sees() {
        assert_eq!(after(&[], None), car(20.0, Some(2.0)).unwrap());
        // 1 m 를 옮긴 차를 0.25초 안에 거의 따라간다.
        let moved = after(&[car(19.0, Some(1.0)); 5], None);
        assert!((moved.distance - 19.24).abs() < 0.01 && (moved.lateral.unwrap() - 1.24).abs() < 0.01);
        assert_eq!(after(&[car(12.0, Some(2.4))], None), car(12.0, Some(2.4)).unwrap(), "다른 차");
        // 레이더가 놓친 0.3초는 그 자리에 두고, 그 뒤에는 어디 있는지 모른다.
        for lost in [None, car(23.0, None)] {
            assert_eq!(after(&[lost; 5], None).lateral, Some(2.0));
            assert_eq!(after(&[lost; 6], None).lateral, None);
        }
    }

    #[test]
    fn the_lead_box_takes_the_car_over() {
        let lead = |distance, lateral| Some(Lead { distance, lateral, ..Lead::default() });
        let taken = after(&[None], lead(19.0, 1.4));
        assert_eq!((taken.lateral, taken.distance), (None, 19.75));
        for other in [lead(50.0, 0.0), lead(22.0, 0.1)] {
            assert_eq!(after(&[None], other), car(20.0, Some(2.0)).unwrap(), "앞차는 다른 차다");
        }
    }
}

//! C3 가장자리 빛. 위는 조향, 아래는 크루즈이고 켜져 있는 동안 당근색으로 빛난다.
//! 이 브랜치의 화면에서는 아래 빛이 감속도 보여준다. 세게 줄일수록 붉은빛이 가운데에서 양끝으로 나아가고,
//! 가장 셀 때는 깜빡인다.

use core::f32::consts::PI;

use scene::{Painter, Point, Ribbon};

use crate::state::{DriveState, cruise_state, steer_state};
use crate::tokens::{color, motion, state_glow};
use crate::{Phase, Shown, Ui, ease_out};

/// 당근색과 아이보리의 밝기를 따로 따라가게 해 상태가 바뀔 때 섞이며 넘어간다.
#[derive(Clone, Copy, Debug, Default)]
struct Levels {
    last: Option<f64>,
    on: f32,
    taken_over: f32,
    /// 꺼지기 전 마지막 상태. 꺼지며 모이는 빛의 색이 된다
    lit: DriveState,
}

impl Levels {
    fn follow(&mut self, time: f64, state: DriveState) {
        let goal = |wanted| f32::from(u8::from(state == wanted));
        let (on, taken_over) = (goal(DriveState::Engaged), goal(DriveState::Override));
        let dt = self.last.map_or(f32::INFINITY, |last| (time - last) as f32);
        self.last = Some(time);
        if !(-0.02..=motion::GAP).contains(&dt) {
            (self.on, self.taken_over, self.lit) = (on, taken_over, state);
            return;
        }
        self.on = approach(self.on, on, dt);
        self.taken_over = approach(self.taken_over, taken_over, dt);
        if state != DriveState::Off {
            self.lit = state;
        }
    }
}

fn approach(value: f32, goal: f32, dt: f32) -> f32 {
    let t = state_glow::C3;
    let pace = if goal > value { t.rise } else { t.fall };
    value + (goal - value) * (1.0 - (-dt.max(0.0) / pace).exp())
}

/// 감속에 따라 드는 붉은빛.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Heat {
    /// 붉은 정도 0 ~ 1
    share: f32,
    /// 빛 전체의 밝기. 깜빡이며 어두운 동안만 1 보다 작다
    light: f32,
}

impl Heat {
    const NONE: Self = Self { share: 0.0, light: 1.0 };
}

/// 감속도에서 [`Heat`]를 정한다.
#[derive(Debug, Default)]
struct Brake {
    /// 깜빡이기 시작한 시각
    hard_since: Option<f64>,
}

impl Brake {
    /// 이보다 약하면 발을 뗀 정도라 색을 바꾸지 않는다(m/s²)
    const FROM: f32 = 0.3;
    /// 다 붉어지고 깜빡이기 시작하는 감속도. 크루즈는 4.0 까지 요구한다
    const FULL: f32 = 3.5;
    /// 깜빡임을 멈추는 감속도
    const RELEASE: f32 = 3.0;
    /// 1초에 깜빡이는 횟수. 차의 급제동 경고등과 같다
    const BLINK: f64 = 4.0;
    /// 깜빡이며 어두운 동안 남는 밝기
    const DARK: f32 = 0.12;

    fn follow(&mut self, time: f64, decel: f32, calm: bool) -> Heat {
        let hard = decel >= if self.hard_since.is_some() { Self::RELEASE } else { Self::FULL };
        self.hard_since = hard.then(|| self.hard_since.filter(|since| *since <= time).unwrap_or(time));
        let dark = self
            .hard_since
            .is_some_and(|since| !calm && ((time - since) * Self::BLINK + 0.01).fract() > 0.55);
        Heat {
            share: if hard {
                1.0
            } else {
                ((decel - Self::FROM) / (Self::FULL - Self::FROM)).clamp(0.0, 1.0)
            },
            light: if dark { Self::DARK } else { 1.0 },
        }
    }
}

/// 가운데에서 양끝으로 나아가는 붉은빛. 자리는 가운데 0, 화면 끝 1 이다.
#[derive(Clone, Copy, Debug)]
struct Red {
    /// 붉은빛이 닿은 자리. 끝까지 진해지도록 1 을 넘어간다
    front: f32,
    light: f32,
}

impl Red {
    /// 앞머리가 옅어지는 폭
    const SOFT: f32 = 0.35;
    /// 띠를 나누는 자리. 앞머리와 위로 사라지는 빛이 매끄럽게 보일 만큼이다
    const ROWS: usize = 65;
    const COLUMNS: [f32; 9] = [0.0, 0.3, 0.5, 0.65, 0.76, 0.84, 0.9, 0.95, 1.0];

    fn new(heat: Heat) -> Self {
        Self { front: heat.share * (1.0 + Self::SOFT), light: heat.light }
    }

    /// 그 자리에 붉은빛이 찬 정도.
    fn at(&self, across: f32) -> f32 {
        let k = ((self.front - across) / Self::SOFT).clamp(0.0, 1.0);
        k * k * (3.0 - 2.0 * k)
    }

    /// 아래 끝에서 `up`만큼 떨어진 곳의 진하기. 켜져 있던 빛을 덮도록 조금 더 진하다.
    fn rise(up: f32) -> f32 {
        let t = state_glow::C3;
        let fall = |reach: f32| (1.0 - (up / reach).powi(2)).max(0.0).powi(2);
        1.0 - (1.0 - t.rim_alpha * 1.15 * fall(t.rim_y * 1.15)) * (1.0 - t.wide_alpha * 1.2 * fall(t.wide_y))
    }

    fn draw(self, ui: &Ui<'_>, y: f32, p: &mut Painter<'_>) {
        let (high, half) = (state_glow::C3.wide_y, ui.width() / 2.0);
        let rows: [[Point; 2]; Self::ROWS] = core::array::from_fn(|i| {
            let x = ui.width() * i as f32 / (Self::ROWS - 1) as f32;
            [Point::new(x, y - high), Point::new(x, y)]
        });
        let rise = Self::COLUMNS.map(|u| Self::rise((1.0 - u) * high) * self.light);
        let ribbon = Ribbon::new(&rows).columns(&Self::COLUMNS).sides(false, false).ends(false, false);
        p.ribbon(ribbon, |at| {
            let across = (at.point.x - half).abs() / half;
            color::status::DANGER.alpha(self.at(across) * rise[at.column])
        });
    }
}

#[derive(Debug, Default)]
struct EdgeGlow {
    levels: Levels,
    phase: Phase,
}

impl EdgeGlow {
    fn draw(&mut self, ui: &Ui<'_>, y: f32, state: DriveState, heat: Heat, p: &mut Painter<'_>) {
        let t = state_glow::C3;
        self.levels.follow(ui.time, state);
        let shown = self.phase.follow(ui, state != DriveState::Off);
        let (width, center) = (ui.width(), Point::new(ui.width() / 2.0, y));
        let wide = match shown.flow {
            None => 1.0,
            Some(flow) if shown.on => 0.22 + 0.78 * ease_out(flow),
            Some(flow) => 1.0 - 0.72 * ease_out(flow),
        };
        let levels = [(t.on, self.levels.on), (t.override_, self.levels.taken_over * t.override_strength)];
        for (color, level) in levels.into_iter().filter(|(_, level)| *level >= 0.01) {
            let level = level * heat.light;
            p.glow(center, width * t.wide_x * wide, t.wide_y, color, t.wide_alpha * level);
            p.glow(center, width * t.rim_x * wide, t.rim_y, color, t.rim_alpha * level);
        }
        if heat.share > 0.0 {
            // 아직 닿지 않은 양쪽에는 켜져 있던 색이 그대로 남는다.
            Red::new(heat).draw(ui, y, p);
        }
        self.draw_flow(ui, center, shown, p);
    }

    /// 켜지면 빛이 가운데에서 양쪽으로 한 번 퍼지고, 꺼지면 가운데로 모이며 사라진다.
    fn draw_flow(&self, ui: &Ui<'_>, center: Point, shown: Shown, p: &mut Painter<'_>) {
        let Some(flow) = shown.flow else { return };
        let t = state_glow::C3;
        let u = if shown.on { ease_out(flow) } else { 1.0 - ease_out(flow) };
        let strength = (PI * (flow * 0.92 + 0.08).min(1.0)).sin();
        let color = match self.levels.lit {
            DriveState::Override => t.override_,
            _ if shown.on => t.sweep,
            _ => t.on,
        };
        for side in [-1.0, 1.0] {
            let at = Point::new(center.x + side * u * ui.width() * t.travel, center.y);
            p.glow(at, t.sweep_x, t.sweep_y, color, t.sweep_alpha * strength);
            p.glow(at, t.core_x, t.core_y, t.core, t.core_alpha * strength);
        }
    }
}

#[derive(Debug, Default)]
pub struct StateGlow {
    steer: EdgeGlow,
    cruise: EdgeGlow,
    brake: Brake,
}

impl StateGlow {
    pub fn draw(&mut self, ui: &Ui<'_>, p: &mut Painter<'_>) {
        self.steer.draw(ui, 0.0, steer_state(ui.now), Heat::NONE, p);
        let decel = ui.now.hud.as_ref().map_or(0.0, |hud| hud.decel);
        let heat = self.brake.follow(ui.time, decel, ui.calm);
        self.cruise.draw(ui, ui.height(), ui.cruise_drive(cruise_state(ui.now)), heat, p);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn taking_over_blends_from_carrot_to_ivory() {
        let mut levels = Levels::default();
        levels.follow(0.0, DriveState::Engaged);
        assert_eq!((levels.on, levels.taken_over), (1.0, 0.0));
        levels.follow(0.05, DriveState::Override);
        assert!(levels.on > 0.8 && levels.taken_over > 0.3 && levels.taken_over < 0.4);
        levels.follow(0.10, DriveState::Off);
        assert_eq!(levels.lit, DriveState::Override);
    }

    #[test]
    fn a_long_gap_starts_over() {
        let mut levels = Levels::default();
        levels.follow(0.0, DriveState::Engaged);
        levels.follow(3.0, DriveState::Off);
        assert_eq!((levels.on, levels.lit), (0.0, DriveState::Off));
    }

    #[test]
    fn harder_braking_reddens_more() {
        let share = |decel| Brake::default().follow(0.0, decel, false).share;
        assert_eq!([0.0, 0.3].map(share), [0.0; 2]);
        let steps = [0.6, 1.0, 2.0, 3.0, 3.5].map(share);
        assert!(
            steps.is_sorted_by(|a, b| a < b) && steps[0] > 0.0 && steps[3] < 1.0 && steps[4] == 1.0,
            "{steps:?}"
        );
    }

    #[test]
    fn red_advances_from_the_middle_to_the_edges() {
        let red = |decel, across| Red::new(Brake::default().follow(0.0, decel, false)).at(across);
        // 약하게 줄이면 가운데에만 있고, 셀수록 밖으로 나아가 가장 셀 때 양끝까지 찬다.
        assert!(red(1.0, 0.0) > 0.7 && red(1.0, 0.35) == 0.0);
        assert!(red(2.0, 0.3) == 1.0 && red(2.0, 0.8) == 0.0);
        assert!(red(2.8, 0.6) == 1.0 && red(2.8, 1.0) < 0.3);
        assert_eq!(red(3.5, 1.0), 1.0);
        for across in [0.0, 0.25, 0.5, 0.75, 1.0] {
            let steps = [0.3, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5].map(|decel| red(decel, across));
            assert!(steps.is_sorted() && steps[0] == 0.0, "{across}: {steps:?}");
        }
    }

    #[test]
    fn only_the_hardest_braking_blinks() {
        // 20 Hz 로 그린 한 줄. 밝으면 `#`
        let mut brake = Brake::default();
        let mut row = |from: u32, decel, calm| {
            (from..from + 10)
                .map(|i| brake.follow(f64::from(i) * 0.05, decel, calm))
                .map(|heat| if heat.light < 1.0 { '.' } else { '#' })
                .collect::<String>()
        };
        assert_eq!(row(0, 3.4, false), "##########");
        assert_eq!(row(10, 3.6, false), "###..###..");
        // 한 번 깜빡이면 조금 약해져도 이어지고, 그보다 약해지면 그친다.
        assert_eq!(row(20, 3.1, false), "###..###..");
        assert_eq!(row(30, 2.9, false), "##########");
        assert_eq!(row(40, 3.1, false), "##########");
        // 화면을 덮는 경고가 떠 있으면 깜빡이지 않는다.
        assert_eq!(row(50, 3.9, true), "##########");
        // 시각이 되돌아가도 다시 센다.
        assert_eq!(row(7, 3.9, false), "###..###..");
    }
}

//! 이 브랜치의 화면. 도로와 빛, 알림은 모던 화면의 것을 쓰고 운전 정보는 [`crate::msxy`]가 그린다.
//!
//! 운전자 감시, 시각, 차선 모드처럼 이 브랜치가 쓰지 않는 표시는 여기서 뺀다.

use scene::{Painter, Scene};

use super::{Frame, road};
use crate::layout::{Layout, Memory};
use crate::{Layer, Layers, Ui, drive, msxy, road as on_road, safety, status};

#[derive(Default)]
pub(super) struct Parts {
    road: road::Parts,
    state_glow: drive::state_glow::StateGlow,
    side_light: safety::side_light::SideLight,
    plot: status::plot::Plot,
    signal: msxy::Signal,
}

/// 도로 위 그림 가운데 쓰지 않는 것.
const UNUSED: [Layer; 4] = [Layer::CurveWall, Layer::FollowLine, Layer::LaneMode, Layer::DriverMonitor];

/// 설정 `ShowLaneInfo`. 1 은 차선, 2 는 도로 경계까지다. 경계 색은 기존 화면처럼 확실한 정도를 따른다.
fn road_layers(ui: &Ui<'_>, layers: Layers) -> Layers {
    let lane_info = ui.now.hud.as_ref().map_or(1, |hud| hud.lane_info);
    let layers = layers.without(UNUSED);
    match lane_info {
        ..=0 => layers.without([Layer::LaneLine, Layer::RoadEdge]),
        1 => layers.without([Layer::RoadEdge]),
        _ => layers,
    }
}

impl Parts {
    pub fn draw(&mut self, ui: &Ui<'_>, frame: &Frame<'_>, memory: &mut Memory, scene: &mut Scene) {
        let has = |layer| frame.layers.has(layer);
        if !ui.now.drive.started {
            if has(Layer::Standby) {
                status::standby::draw(ui, &mut Painter::new(scene));
            }
            return;
        }
        self.plot.follow(ui);
        let mut layout = Layout::new(ui, memory);
        (layout.guide, layout.road_top) = (None, msxy::SPEED_END);
        let on_road_frame = Frame { layers: road_layers(ui, frame.layers), ..*frame };
        let projection = on_road::projection(ui, frame.eye(ui.device));
        if ui.now.shell.hide_road {
            // 클러스터 화면이 도로를 대신 보여주면 운전 정보만 남긴다.
            self.road.forget_road();
        } else {
            self.road.draw_camera(ui, &on_road_frame, &projection, &mut Painter::new(scene));
            self.road.draw(ui, &on_road_frame, &layout, projection, &[], scene);
        }
        let p = &mut Painter::new(scene);
        if has(Layer::StateGlow) {
            self.state_glow.draw(ui, p);
        }
        if has(Layer::SideLight) {
            self.side_light.draw(ui, p);
        }
        if has(Layer::Alert) {
            safety::alert::draw_under(ui, &layout.cards, p);
        }
        if has(Layer::Plot) {
            self.plot.draw(ui, &layout, p);
        }
        if has(Layer::Hud) {
            msxy::draw(ui, &layout.cards, &mut self.signal, p);
        }
        if has(Layer::Alert) {
            safety::alert::draw(ui, &memory.cards, p);
        }
    }
}

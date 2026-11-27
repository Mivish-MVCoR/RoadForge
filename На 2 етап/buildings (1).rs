//! Будинки RoadForge: геометрія ділянки, малювання зверху, прив'язка до краю дороги.
//!
//! Локальна система будинку: `u` — вбік (side), `v` — до дороги (front).
//! `v = 0` — центр будинку, `v = LOT_FRONT` — край асфальту (кінець під'їзної доріжки).

use macroquad::prelude::*;

use crate::road_geometry::{cubic_point, cubic_tangent, lane_edge_offsets_at_length};
use crate::road_mesh::ROAD_STYLE;
use crate::roads::RoadSegment;

pub const HOUSE_VARIANTS: u8 = 4;

const LOT_HALF_WIDTH: f32 = 95.0;
const LOT_BACK: f32 = 75.0;
const LOT_FRONT: f32 = 125.0;
const DRIVEWAY_CENTER: f32 = 50.0;
const SPOT_REACH: f32 = 300.0;
const SPOT_END_MARGIN: f32 = 90.0;
const MIN_HOUSE_SPACING: f32 = 190.0;
const PLACEMENT_TOLERANCE: f32 = 8.0;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum DrawStyle {
    Normal,
    Ghost,
    Invalid,
}

impl DrawStyle {
    fn apply(self, color: Color) -> Color {
        match self {
            DrawStyle::Normal => color,
            DrawStyle::Ghost => Color::new(color.r, color.g, color.b, color.a * 0.65),
            DrawStyle::Invalid => Color::new(
                color.r * 0.4 + 0.6,
                color.g * 0.4,
                color.b * 0.4,
                color.a * 0.65,
            ),
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum BuildingKind {
    Home,
    Work,
}

#[derive(Clone, Copy, Debug)]
pub struct BuildingSpot {
    /// Точка на краю асфальту, куди впирається ділянка.
    pub anchor: Vec2,
    /// Одиничний напрямок від будинку до дороги.
    pub front: Vec2,
}

#[derive(Clone, Copy, Debug)]
pub struct Building {
    pub kind: BuildingKind,
    pub center: Vec2,
    pub front: Vec2,
    pub variant: u8,
}

struct HousePalette {
    wall: Color,
    roof: Color,
    garage_roof: Color,
}

fn palette(variant: u8) -> HousePalette {
    match variant % HOUSE_VARIANTS {
        // рожеві стіни, сіро-коричневий дах (як у Сімпсонів)
        0 => HousePalette {
            wall: Color::new(0.95, 0.66, 0.58, 1.0),
            roof: Color::new(0.47, 0.42, 0.38, 1.0),
            garage_roof: Color::new(0.42, 0.38, 0.35, 1.0),
        },
        1 => HousePalette {
            wall: Color::new(0.95, 0.90, 0.74, 1.0),
            roof: Color::new(0.62, 0.30, 0.22, 1.0),
            garage_roof: Color::new(0.56, 0.27, 0.20, 1.0),
        },
        2 => HousePalette {
            wall: Color::new(0.62, 0.76, 0.88, 1.0),
            roof: Color::new(0.30, 0.34, 0.42, 1.0),
            garage_roof: Color::new(0.27, 0.31, 0.38, 1.0),
        },
        _ => HousePalette {
            wall: Color::new(0.74, 0.86, 0.70, 1.0),
            roof: Color::new(0.36, 0.26, 0.20, 1.0),
            garage_roof: Color::new(0.32, 0.23, 0.18, 1.0),
        },
    }
}

fn darker(color: Color, factor: f32) -> Color {
    Color::new(color.r * factor, color.g * factor, color.b * factor, color.a)
}

fn fill_quad(points: [Vec2; 4], color: Color) {
    draw_triangle(points[0], points[1], points[2], color);
    draw_triangle(points[0], points[2], points[3], color);
}

fn shifted(points: [Vec2; 4], offset: Vec2) -> [Vec2; 4] {
    [
        points[0] + offset,
        points[1] + offset,
        points[2] + offset,
        points[3] + offset,
    ]
}

impl Building {
    pub fn new(spot: BuildingSpot, kind: BuildingKind, variant: u8) -> Self {
        Self {
            kind,
            center: spot.anchor - spot.front * LOT_FRONT,
            front: spot.front,
            variant: variant % HOUSE_VARIANTS,
        }
    }

    pub fn side(&self) -> Vec2 {
        Vec2::new(-self.front.y, self.front.x)
    }

    pub fn to_world(&self, u: f32, v: f32) -> Vec2 {
        self.center + self.side() * u + self.front * v
    }

    pub fn to_local(&self, point: Vec2) -> Vec2 {
        let delta = point - self.center;
        Vec2::new(delta.dot(self.side()), delta.dot(self.front))
    }

    /// Місце, де в'їзд виходить на дорогу (для майбутніх машин).
    #[allow(dead_code)]
    pub fn entrance(&self) -> Vec2 {
        match self.kind {
            BuildingKind::Home => self.to_world(DRIVEWAY_CENTER, LOT_FRONT),
            BuildingKind::Work => self.to_world(0.0, LOT_FRONT),
        }
    }

    fn corners(&self, u0: f32, u1: f32, v0: f32, v1: f32) -> [Vec2; 4] {
        [
            self.to_world(u0, v0),
            self.to_world(u1, v0),
            self.to_world(u1, v1),
            self.to_world(u0, v1),
        ]
    }

    fn fill(&self, u0: f32, u1: f32, v0: f32, v1: f32, color: Color) {
        fill_quad(self.corners(u0, u1, v0, v1), color);
    }

    fn outline(&self, u0: f32, u1: f32, v0: f32, v1: f32, thickness: f32, color: Color) {
        let c = self.corners(u0, u1, v0, v1);
        for index in 0..4 {
            let a = c[index];
            let b = c[(index + 1) % 4];
            draw_line(a.x, a.y, b.x, b.y, thickness, color);
        }
    }

    fn line(&self, u0: f32, v0: f32, u1: f32, v1: f32, thickness: f32, color: Color) {
        let a = self.to_world(u0, v0);
        let b = self.to_world(u1, v1);
        draw_line(a.x, a.y, b.x, b.y, thickness, color);
    }
}

fn draw_tree(b: &Building, u: f32, v: f32, radius: f32, style: DrawStyle) {
    let c = b.to_world(u, v);
    draw_circle(c.x + 6.0, c.y + 8.0, radius, style.apply(Color::new(0.0, 0.0, 0.0, 0.25)));
    draw_circle(c.x, c.y, radius, style.apply(Color::new(0.13, 0.33, 0.16, 1.0)));
    draw_circle(
        c.x - radius * 0.15,
        c.y - radius * 0.15,
        radius * 0.7,
        style.apply(Color::new(0.19, 0.44, 0.22, 1.0)),
    );
    draw_circle(
        c.x - radius * 0.3,
        c.y - radius * 0.3,
        radius * 0.3,
        style.apply(Color::new(0.26, 0.54, 0.28, 1.0)),
    );
}

fn draw_bush(b: &Building, u: f32, v: f32, radius: f32, style: DrawStyle) {
    let c = b.to_world(u, v);
    draw_circle(c.x + 2.0, c.y + 3.0, radius, style.apply(Color::new(0.0, 0.0, 0.0, 0.22)));
    draw_circle(c.x, c.y, radius, style.apply(Color::new(0.16, 0.38, 0.18, 1.0)));
    draw_circle(
        c.x - radius * 0.25,
        c.y - radius * 0.25,
        radius * 0.5,
        style.apply(Color::new(0.24, 0.50, 0.26, 1.0)),
    );
}

fn work_accent(variant: u8) -> Color {
    match variant % HOUSE_VARIANTS {
        0 => Color::new(0.20, 0.45, 0.80, 1.0),
        1 => Color::new(0.90, 0.50, 0.15, 1.0),
        2 => Color::new(0.20, 0.60, 0.40, 1.0),
        _ => Color::new(0.78, 0.25, 0.25, 1.0),
    }
}

fn parked_car_color(index: usize) -> Color {
    match index % 5 {
        0 => Color::new(0.80, 0.20, 0.20, 1.0),
        1 => Color::new(0.20, 0.40, 0.80, 1.0),
        2 => Color::new(0.85, 0.85, 0.85, 1.0),
        3 => Color::new(0.15, 0.15, 0.17, 1.0),
        _ => Color::new(0.90, 0.75, 0.20, 1.0),
    }
}

fn draw_work(b: &Building, style: DrawStyle) {
    let paint = |color: Color| style.apply(color);
    let ink = paint(Color::new(0.10, 0.09, 0.08, 1.0));
    let accent = paint(work_accent(b.variant));

    // Тінь будівлі.
    fill_quad(
        shifted(b.corners(-80.0, 80.0, -60.0, 30.0), vec2(8.0, 10.0)),
        paint(Color::new(0.0, 0.0, 0.0, 0.28)),
    );

    // Газон і паркінг перед будівлею.
    b.fill(-LOT_HALF_WIDTH, LOT_HALF_WIDTH, -LOT_BACK, LOT_FRONT, paint(Color::new(0.20, 0.42, 0.22, 1.0)));
    b.fill(-90.0, 90.0, 30.0, LOT_FRONT, paint(Color::new(0.20, 0.20, 0.22, 1.0)));

    // Розмітка місць; по центру лишається проїзд від дороги до проїзної частини паркінгу.
    let stall = paint(Color::new(0.92, 0.92, 0.92, 1.0));
    let mut u = -80.0;
    while u <= 80.0 {
        b.line(u, 46.0, u, 66.0, 1.5, stall);
        if u.abs() >= 17.0 {
            b.line(u, 96.0, u, 116.0, 1.5, stall);
        }
        u += 16.0;
    }
    b.line(-80.0, 46.0, 80.0, 46.0, 1.5, stall);
    b.line(-80.0, 116.0, -16.0, 116.0, 1.5, stall);
    b.line(16.0, 116.0, 80.0, 116.0, 1.5, stall);

    // Припарковані авто в частині місць.
    for index in 0..10usize {
        let center_u = -72.0 + index as f32 * 16.0;
        for (row, center_v) in [(0usize, 56.0f32), (1usize, 106.0f32)] {
            if row == 1 && center_u.abs() < 17.0 {
                continue;
            }
            if (index * 5 + row * 3 + b.variant as usize) % 3 == 0 {
                continue;
            }
            let color = paint(parked_car_color(index + row * 2));
            b.fill(center_u - 5.0, center_u + 5.0, center_v - 8.0, center_v + 8.0, color);
            b.fill(center_u - 4.0, center_u + 4.0, center_v - 3.0, center_v + 3.0, paint(Color::new(0.10, 0.12, 0.15, 0.7)));
        }
    }

    // Офіс з плоским дахом, парапет, світлові ліхтарі, кондиціонери.
    b.fill(-80.0, 80.0, -60.0, 30.0, paint(Color::new(0.58, 0.60, 0.62, 1.0)));
    b.fill(-76.0, 76.0, -56.0, 26.0, paint(Color::new(0.76, 0.78, 0.80, 1.0)));
    b.outline(-80.0, 80.0, -60.0, 30.0, 1.5, ink);
    b.fill(-80.0, 80.0, 26.0, 30.0, accent);
    for index in 0..4 {
        let u0 = -64.0 + index as f32 * 34.0;
        b.fill(u0, u0 + 22.0, -44.0, -24.0, paint(Color::new(0.55, 0.75, 0.88, 1.0)));
        b.outline(u0, u0 + 22.0, -44.0, -24.0, 1.0, ink);
    }
    for u0 in [-70.0f32, -8.0, 54.0] {
        b.fill(u0, u0 + 14.0, -4.0, 10.0, paint(Color::new(0.50, 0.52, 0.54, 1.0)));
        b.outline(u0, u0 + 14.0, -4.0, 10.0, 1.0, ink);
        b.line(u0 + 2.0, 3.0, u0 + 12.0, 3.0, 1.0, ink);
    }

    // Вхідний козирок.
    b.fill(-22.0, 22.0, 30.0, 42.0, accent);
    b.outline(-22.0, 22.0, 30.0, 42.0, 1.0, ink);

    // Дерева на задньому дворі.
    draw_tree(b, -86.0, -66.0, 8.0, style);
    draw_tree(b, 86.0, -66.0, 8.0, style);
}

pub fn draw_building(b: &Building, style: DrawStyle) {
    match b.kind {
        BuildingKind::Home => draw_home(b, style),
        BuildingKind::Work => draw_work(b, style),
    }
}

fn draw_home(b: &Building, style: DrawStyle) {
    let p = palette(b.variant);
    let paint = |color: Color| style.apply(color);
    let ink = paint(Color::new(0.10, 0.09, 0.08, 1.0));

    // Тінь від будинку й гаража (світло зверху-ліворуч).
    let shadow = paint(Color::new(0.0, 0.0, 0.0, 0.28));
    let offset = vec2(7.0, 9.0);
    fill_quad(shifted(b.corners(-75.0, 25.0, -45.0, 45.0), offset), shadow);
    fill_quad(shifted(b.corners(25.0, 75.0, -25.0, 45.0), offset), shadow);

    // Газон зі смугами.
    b.fill(-LOT_HALF_WIDTH, LOT_HALF_WIDTH, -LOT_BACK, LOT_FRONT, paint(Color::new(0.20, 0.42, 0.22, 1.0)));
    for stripe in (0..10).step_by(2) {
        let u0 = -LOT_HALF_WIDTH + stripe as f32 * 19.0;
        b.fill(u0, u0 + 19.0, -LOT_BACK, LOT_FRONT, paint(Color::new(0.23, 0.46, 0.25, 1.0)));
    }

    // Під'їзна доріжка з розширенням біля дороги і швами.
    let concrete = paint(Color::new(0.62, 0.62, 0.60, 1.0));
    b.fill(28.0, 72.0, 45.0, 115.0, concrete);
    fill_quad(
        [
            b.to_world(28.0, 115.0),
            b.to_world(72.0, 115.0),
            b.to_world(78.0, LOT_FRONT),
            b.to_world(22.0, LOT_FRONT),
        ],
        concrete,
    );
    let joint = paint(Color::new(0.50, 0.50, 0.48, 1.0));
    let mut v = 65.0;
    while v < LOT_FRONT {
        b.line(28.0, v, 72.0, v, 1.0, joint);
        v += 20.0;
    }

    // Доріжка до ґанку.
    b.fill(-44.0, -36.0, 58.0, LOT_FRONT, concrete);

    // Стіни (видно як карниз) і ґанок.
    b.fill(-75.0, 25.0, -45.0, 45.0, paint(p.wall));
    b.fill(25.0, 75.0, -25.0, 45.0, paint(p.wall));
    b.fill(-54.0, -26.0, 45.0, 58.0, paint(Color::new(0.80, 0.79, 0.76, 1.0)));
    b.line(-54.0, 52.0, -26.0, 52.0, 1.0, joint);
    b.outline(-54.0, -26.0, 45.0, 58.0, 1.0, ink);
    b.outline(-75.0, 25.0, -45.0, 45.0, 1.5, ink);
    b.outline(25.0, 75.0, -25.0, 45.0, 1.5, ink);

    // Двосхилий дах основного будинку.
    let roof = paint(p.roof);
    let roof_shade = paint(darker(p.roof, 0.80));
    b.fill(-72.0, 22.0, -42.0, 0.0, roof);
    b.fill(-72.0, 22.0, 0.0, 42.0, roof_shade);
    let shingle = paint(Color::new(0.0, 0.0, 0.0, 0.12));
    let mut row = -42.0;
    while row <= 42.0 {
        b.line(-72.0, row, 22.0, row, 1.0, shingle);
        row += 10.0;
    }
    b.line(-72.0, 0.0, 22.0, 0.0, 2.0, paint(darker(p.roof, 0.62)));

    // Нижчий дах гаража.
    let garage = paint(p.garage_roof);
    let garage_shade = paint(darker(p.garage_roof, 0.80));
    b.fill(28.0, 72.0, -22.0, 10.0, garage);
    b.fill(28.0, 72.0, 10.0, 42.0, garage_shade);
    let mut row = -22.0;
    while row <= 42.0 {
        b.line(28.0, row, 72.0, row, 1.0, shingle);
        row += 8.0;
    }
    b.line(28.0, 10.0, 72.0, 10.0, 2.0, paint(darker(p.garage_roof, 0.62)));

    // Двері гаража (тонка темна смуга по фасаду).
    b.fill(31.0, 69.0, 43.0, 45.0, paint(Color::new(0.30, 0.28, 0.26, 1.0)));

    // Димохід.
    b.fill(-58.0, -48.0, -30.0, -20.0, paint(Color::new(0.62, 0.27, 0.22, 1.0)));
    b.fill(-56.0, -50.0, -28.0, -22.0, paint(Color::new(0.20, 0.12, 0.10, 1.0)));
    b.outline(-58.0, -48.0, -30.0, -20.0, 1.0, ink);

    // Кущі перед фасадом, дерева, поштова скринька.
    draw_bush(b, -68.0, 53.0, 6.0, style);
    draw_bush(b, -12.0, 53.0, 6.0, style);
    draw_bush(b, 8.0, 53.0, 6.0, style);
    draw_tree(b, -75.0, 100.0, 20.0, style);
    draw_tree(b, 72.0, -55.0, 14.0, style);
    b.fill(-4.0, 4.0, 116.0, 122.0, paint(Color::new(0.20, 0.30, 0.70, 1.0)));
}

pub fn draw_buildings(buildings: &[Building]) {
    for building in buildings {
        draw_building(building, DrawStyle::Normal);
    }
}

fn distance_to_segment(point: Vec2, a: Vec2, b: Vec2) -> f32 {
    let ab = b - a;
    let length_squared = ab.length_squared();
    if length_squared <= f32::EPSILON {
        return point.distance(a);
    }
    let t = ((point - a).dot(ab) / length_squared).clamp(0.0, 1.0);
    point.distance(a + ab * t)
}

fn distance_to_road(point: Vec2, road: &RoadSegment) -> f32 {
    let steps = 64;
    let mut best = f32::MAX;
    let mut previous = cubic_point(road, 0.0);
    for step in 1..=steps {
        let next = cubic_point(road, step as f32 / steps as f32);
        best = best.min(distance_to_segment(point, previous, next));
        previous = next;
    }
    best
}

fn approx_length(road: &RoadSegment) -> f32 {
    let steps = 24;
    let mut length = 0.0;
    let mut previous = cubic_point(road, 0.0);
    for step in 1..=steps {
        let next = cubic_point(road, step as f32 / steps as f32);
        length += previous.distance(next);
        previous = next;
    }
    length
}

/// Мінімальна відстань від осі до краю асфальту (для перевірки перекриття).
fn road_min_extent(road: &RoadSegment) -> f32 {
    let edges = lane_edge_offsets_at_length(&road.profile, 0.5, approx_length(road));
    match (edges.first(), edges.last()) {
        (Some(first), Some(last)) => first.abs().min(last.abs()) + ROAD_STYLE.edge_margin,
        _ => ROAD_STYLE.edge_margin,
    }
}

/// Знаходить місце для будинку: найближча дорога до курсора, бік визначається курсором.
pub fn find_building_spot(point: Vec2, roads: &[RoadSegment]) -> Option<BuildingSpot> {
    let mut best: Option<(f32, BuildingSpot)> = None;

    for road in roads {
        let length = approx_length(road);
        if length < SPOT_END_MARGIN * 2.0 {
            continue;
        }

        let samples = 80;
        let mut nearest_t = 0.0f32;
        let mut nearest = f32::MAX;
        for step in 0..=samples {
            let t = step as f32 / samples as f32;
            let distance = cubic_point(road, t).distance(point);
            if distance < nearest {
                nearest = distance;
                nearest_t = t;
            }
        }
        if nearest > SPOT_REACH {
            continue;
        }

        let axis = cubic_point(road, nearest_t);
        if axis.distance(road.start) < SPOT_END_MARGIN || axis.distance(road.end) < SPOT_END_MARGIN {
            continue;
        }

        let tangent = cubic_tangent(road, nearest_t);
        let normal = Vec2::new(-tangent.y, tangent.x);
        let side = if (point - axis).dot(normal) >= 0.0 { 1.0 } else { -1.0 };
        let edges = lane_edge_offsets_at_length(&road.profile, nearest_t, length);
        let (Some(&first), Some(&last)) = (edges.first(), edges.last()) else {
            continue;
        };
        let offset = if side > 0.0 {
            last + ROAD_STYLE.edge_margin
        } else {
            first - ROAD_STYLE.edge_margin
        };

        let spot = BuildingSpot {
            anchor: axis + normal * offset,
            front: -normal * side,
        };
        if best.map_or(true, |(distance, _)| nearest < distance) {
            best = Some((nearest, spot));
        }
    }

    best.map(|(_, spot)| spot)
}

/// Чи можна поставити будинок: не впритул до інших будинків і не на дорозі.
pub fn can_place(candidate: &Building, buildings: &[Building], roads: &[RoadSegment]) -> bool {
    if buildings
        .iter()
        .any(|other| other.center.distance(candidate.center) < MIN_HOUSE_SPACING)
    {
        return false;
    }

    let probes = [
        candidate.center,
        candidate.to_world(-LOT_HALF_WIDTH, -LOT_BACK),
        candidate.to_world(LOT_HALF_WIDTH, -LOT_BACK),
        candidate.to_world(-LOT_HALF_WIDTH, LOT_FRONT),
        candidate.to_world(LOT_HALF_WIDTH, LOT_FRONT),
    ];
    for road in roads {
        let limit = road_min_extent(road) - PLACEMENT_TOLERANCE;
        if probes.iter().any(|probe| distance_to_road(*probe, road) < limit) {
            return false;
        }
    }
    true
}

/// Стирання: прибирає будинок, якщо курсор над його ділянкою.
pub fn erase_buildings_at(buildings: &mut Vec<Building>, point: Vec2) {
    buildings.retain(|building| {
        let local = building.to_local(point);
        !(local.x.abs() <= LOT_HALF_WIDTH && local.y >= -LOT_BACK && local.y <= LOT_FRONT)
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    fn horizontal_road() -> RoadSegment {
        RoadSegment::straight(vec2(0.0, 0.0), vec2(1000.0, 0.0))
    }

    #[test]
    fn spot_lands_on_road_edge_and_faces_the_road() {
        let spot = find_building_spot(vec2(500.0, 200.0), &[horizontal_road()]).unwrap();
        assert!(spot.anchor.distance(vec2(500.0, 74.0)) < 1.0);
        assert!(spot.front.distance(vec2(0.0, -1.0)) < 0.01);
    }

    #[test]
    fn spot_on_opposite_side_is_mirrored() {
        let spot = find_building_spot(vec2(500.0, -200.0), &[horizontal_road()]).unwrap();
        assert!(spot.anchor.distance(vec2(500.0, -74.0)) < 1.0);
        assert!(spot.front.distance(vec2(0.0, 1.0)) < 0.01);
    }

    #[test]
    fn no_spot_near_road_end_or_far_from_road() {
        assert!(find_building_spot(vec2(20.0, 200.0), &[horizontal_road()]).is_none());
        assert!(find_building_spot(vec2(500.0, 900.0), &[horizontal_road()]).is_none());
    }

    #[test]
    fn local_and_world_coordinates_round_trip() {
        let spot = find_building_spot(vec2(500.0, 200.0), &[horizontal_road()]).unwrap();
        let house = Building::new(spot, BuildingKind::Home, 0);
        let local = house.to_local(house.to_world(10.0, 20.0));
        assert!((local.x - 10.0).abs() < 0.001);
        assert!((local.y - 20.0).abs() < 0.001);
    }

    #[test]
    fn house_next_to_road_is_valid_but_not_twice_in_same_place() {
        let roads = [horizontal_road()];
        let spot = find_building_spot(vec2(500.0, 200.0), &roads).unwrap();
        let house = Building::new(spot, BuildingKind::Home, 0);
        assert!(can_place(&house, &[], &roads));
        assert!(!can_place(&house, &[house], &roads));
    }

    #[test]
    fn house_on_top_of_another_road_is_rejected() {
        let house = Building {
            kind: BuildingKind::Home,
            center: vec2(500.0, 199.0),
            front: vec2(0.0, -1.0),
            variant: 0,
        };
        let crossing = RoadSegment::straight(vec2(500.0, -500.0), vec2(500.0, 500.0));
        assert!(!can_place(&house, &[], &[horizontal_road(), crossing]));
    }

    #[test]
    fn erasing_over_lot_removes_house_and_far_point_keeps_it() {
        let spot = find_building_spot(vec2(500.0, 200.0), &[horizontal_road()]).unwrap();
        let house = Building::new(spot, BuildingKind::Home, 1);
        let mut buildings = vec![house];
        erase_buildings_at(&mut buildings, house.center + vec2(2000.0, 0.0));
        assert_eq!(buildings.len(), 1);
        erase_buildings_at(&mut buildings, house.center);
        assert!(buildings.is_empty());
    }

    #[test]
    fn work_entrance_is_on_the_road_edge_anchor() {
        let spot = find_building_spot(vec2(500.0, 200.0), &[horizontal_road()]).unwrap();
        let work = Building::new(spot, BuildingKind::Work, 0);
        assert!(work.entrance().distance(spot.anchor) < 0.01);
        let home = Building::new(spot, BuildingKind::Home, 0);
        assert!(home.entrance().distance(spot.anchor) > 1.0);
    }

    #[test]
    fn every_variant_has_a_palette() {
        for variant in 0..HOUSE_VARIANTS {
            let p = palette(variant);
            assert!(p.roof.a > 0.0 && p.wall.a > 0.0 && p.garage_roof.a > 0.0);
        }
    }
}

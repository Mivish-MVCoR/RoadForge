use macroquad::prelude::Vec2;

pub const MAX_NODE_DIRECTIONS: usize = 8;

#[derive(Clone, Copy, PartialEq)]
pub enum RoadNodeKind {
    Endpoint,
    TwoWay,
    T,
    Cross,
    Y,
}

#[derive(Clone, Copy)]
pub struct RoadNode {
    pub position: Vec2,
    pub kind: RoadNodeKind,
    pub directions: [Vec2; MAX_NODE_DIRECTIONS],
    pub direction_count: usize,
}

#[derive(Clone, Copy)]
pub struct RoadLink {
    pub start: Vec2,
    pub end: Vec2,
}

fn add_direction(directions: &mut Vec<Vec2>, direction: Vec2) {
    if direction.length_squared() <= f32::EPSILON {
        return;
    }
    let direction = direction.normalize();
    if !directions.iter().any(|existing| {
        existing.dot(direction) >= 0.995
            || existing.distance(direction) <= 0.02
    }) {
        directions.push(direction);
    }
}

fn add_opposite_pair(directions: &mut Vec<Vec2>, tangent: Vec2) {
    let tangent = if tangent.length_squared() > f32::EPSILON {
        tangent.normalize()
    } else {
        Vec2::new(1.0, 0.0)
    };
    add_direction(directions, tangent);
    add_direction(directions, tangent * -1.0);
}

pub fn rebuild_road_nodes(
    links: &[RoadLink],
    crossings: &[Vec2],
    cluster_radius: f32,
) -> Vec<RoadNode> {
    let mut anchors = Vec::<Vec2>::new();

    for link in links {
        for point in [link.start, link.end] {
            if let Some(anchor) = anchors.iter_mut().find(|anchor| {
                anchor.distance(point) <= cluster_radius
            }) {
                *anchor = Vec2::new(
                    (anchor.x + point.x) * 0.5,
                    (anchor.y + point.y) * 0.5,
                );
            } else {
                anchors.push(point);
            }
        }
    }

    for crossing in crossings {
        if let Some(anchor) = anchors.iter_mut().find(|anchor| {
            anchor.distance(*crossing) <= cluster_radius
        }) {
            *anchor = Vec2::new(
                (anchor.x + crossing.x) * 0.5,
                (anchor.y + crossing.y) * 0.5,
            );
        } else {
            anchors.push(*crossing);
        }
    }

    let mut nodes = Vec::new();
    for anchor in anchors {
        let mut directions = Vec::<Vec2>::new();

        for link in links {
            let delta = link.end - link.start;
            let length = delta.length();
            if length <= f32::EPSILON {
                continue;
            }
            let tangent = delta / length;

            if link.start.distance(anchor) <= cluster_radius
                || link.end.distance(anchor) <= cluster_radius
            {
                let direction = if link.start.distance(anchor) <= cluster_radius {
                    tangent
                } else {
                    tangent * -1.0
                };
                add_direction(&mut directions, direction);
            }

            let segment = link.end - link.start;
            let length_squared = segment.length_squared();
            if length_squared > f32::EPSILON {
                let projection =
                    ((anchor - link.start).dot(segment) / length_squared).clamp(0.0, 1.0);
                let closest = link.start + segment * projection;
                if closest.distance(anchor) <= cluster_radius
                    && anchor.distance(link.start) > cluster_radius
                    && anchor.distance(link.end) > cluster_radius
                {
                    add_opposite_pair(&mut directions, tangent);
                }
            }
        }

        let degree = directions.len();
        let kind = match degree {
            0 | 1 => RoadNodeKind::Endpoint,
            2 => {
                if directions[0].dot(directions[1]).abs() >= 0.995 {
                    RoadNodeKind::TwoWay
                } else {
                    RoadNodeKind::Y
                }
            }
            3 => RoadNodeKind::T,
            _ => RoadNodeKind::Cross,
        };
        let mut packed = [Vec2::ZERO; MAX_NODE_DIRECTIONS];
        for (slot, direction) in packed.iter_mut().zip(directions.iter()) {
            *slot = *direction;
        }
        nodes.push(RoadNode {
            position: anchor,
            kind,
            directions: packed,
            direction_count: degree.min(MAX_NODE_DIRECTIONS),
        });
    }

    nodes
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn endpoint_to_endpoint_has_endpoint_nodes() {
        let links = [RoadLink {
            start: Vec2::new(-100.0, 0.0),
            end: Vec2::new(100.0, 0.0),
        }];
        let nodes = rebuild_road_nodes(&links, &[], 24.0);
        assert_eq!(nodes.len(), 2);
        assert!(nodes
            .iter()
            .all(|node| node.kind == RoadNodeKind::Endpoint));
    }

    #[test]
    fn detects_t_junction() {
        let links = [
            RoadLink {
                start: Vec2::new(-100.0, 0.0),
                end: Vec2::new(100.0, 0.0),
            },
            RoadLink {
                start: Vec2::new(0.0, 0.0),
                end: Vec2::new(0.0, 100.0),
            },
        ];
        let nodes = rebuild_road_nodes(&links, &[Vec2::new(0.0, 0.0)], 24.0);
        assert!(nodes
            .iter()
            .any(|node| node.position.distance(Vec2::new(0.0, 0.0)) < 24.0
                && node.kind == RoadNodeKind::T));
    }

    #[test]
    fn detects_cross_junction() {
        let links = [
            RoadLink {
                start: Vec2::new(-100.0, 0.0),
                end: Vec2::new(100.0, 0.0),
            },
            RoadLink {
                start: Vec2::new(0.0, -100.0),
                end: Vec2::new(0.0, 100.0),
            },
        ];
        let nodes = rebuild_road_nodes(&links, &[Vec2::new(0.0, 0.0)], 24.0);
        assert!(nodes
            .iter()
            .any(|node| node.position.distance(Vec2::new(0.0, 0.0)) < 24.0
                && node.kind == RoadNodeKind::Cross));
    }

    #[test]
    fn detects_y_junction() {
        let links = [
            RoadLink {
                start: Vec2::new(0.0, 0.0),
                end: Vec2::new(100.0, 80.0),
            },
            RoadLink {
                start: Vec2::new(0.0, 0.0),
                end: Vec2::new(-100.0, 80.0),
            },
        ];
        let nodes = rebuild_road_nodes(&links, &[], 24.0);
        assert!(nodes
            .iter()
            .any(|node| node.position.distance(Vec2::new(0.0, 0.0)) < 24.0
                && node.kind == RoadNodeKind::Y));
    }

    #[test]
    fn middle_to_middle_creates_crossing_direction() {
        let links = [
            RoadLink {
                start: Vec2::new(-100.0, 0.0),
                end: Vec2::new(100.0, 0.0),
            },
            RoadLink {
                start: Vec2::new(0.0, -100.0),
                end: Vec2::new(0.0, 100.0),
            },
        ];
        let nodes = rebuild_road_nodes(&links, &[Vec2::new(0.0, 0.0)], 24.0);
        assert!(nodes
            .iter()
            .any(|node| node.direction_count >= 4));
    }

    #[test]
    fn five_way_node_keeps_all_directions() {
        let links: Vec<RoadLink> = (0..5)
            .map(|i| {
                let angle = i as f32 * std::f32::consts::TAU / 5.0;
                RoadLink {
                    start: Vec2::ZERO,
                    end: Vec2::new(angle.cos(), angle.sin()) * 200.0,
                }
            })
            .collect();
        let nodes = rebuild_road_nodes(&links, &[], 24.0);
        assert!(nodes.iter().any(|node| node.direction_count == 5));
    }
}

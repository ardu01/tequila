//! A camera that goes along streets at a set speed, so that streaming is measured on the same way in every run, as if
//! driving, but without a driver.
//!
//! `survey SECONDS KMH HEADING NAME`: from the road nearest the map's waypoint (or the player, if none is set), the camera keeps to the road ahead (the road
//! node nearest a point [`LOOK_M`] in front of it, if that is ahead; else it turns right until there is one) for so
//! long, and writes where it went, a point every [`EVERY_M`], to `NAME.route` in the shots folder, one `x y z` a line.
//!
//! `fly KMH FILE`: the camera goes along the points of such a file at that speed, [`LIFT`] above them, and the title
//! loads the world around it and ahead of it, as it does for noclip. Its frames are the measure; the log says where it
//! is every ten seconds.
use std::path::{Path, PathBuf};

use super::camera::Pose;
use super::world::World;

/// How high above the road the camera goes: about a driver's eyes in a car.
pub(super) const LIFT: f32 = 1.5;
/// How far ahead a survey looks for the road.
const LOOK_M: f32 = 30.0;
/// How far apart a survey writes its points.
const EVERY_M: f32 = 20.0;
/// How far ahead along the route a flight looks, for which way it faces.
const AHEAD_M: f32 = 25.0;
/// How far a survey turns, in degrees, on a tick without road ahead.
const TURN: f32 = 20.0;
/// How much of the way to the road ahead a survey turns in a tick.
const STEER: f32 = 0.25;
/// Looking a little down, as from a car.
const PITCH: f32 = -2.0;
const FOV: f32 = 50.0;
/// Every so long the log says where a flight is.
const SAYS_MS: u128 = 10_000;

/// Which way from `from` to `to`, in degrees as a pose has it: 0 is north (+y), 90 west (-x).
pub(super) fn heading(from: [f32; 3], to: [f32; 3]) -> f32 {
    (from[0] - to[0]).atan2(to[1] - from[1]).to_degrees()
}

/// The way to go for a heading in degrees (0 north, 90 west), on the ground.
fn way(degrees: f32) -> [f32; 2] {
    let r = degrees.to_radians();
    [-r.sin(), r.cos()]
}

fn unit(v: [f32; 2]) -> Option<[f32; 2]> {
    let len = v[0].hypot(v[1]);
    (len > 1e-3).then(|| [v[0] / len, v[1] / len])
}

/// Turned right (clockwise seen from above) by `degrees`.
fn right(v: [f32; 2], degrees: f32) -> [f32; 2] {
    let (s, c) = degrees.to_radians().sin_cos();
    [v[0] * c + v[1] * s, -v[0] * s + v[1] * c]
}

/// A survey's next way, from where it is, which way it goes and the road node nearest the point ahead: a little towards
/// that node if it is ahead (and its road's height), else turned right.
fn steer(at: [f32; 3], going: [f32; 2], node: Option<[f32; 3]>) -> ([f32; 2], Option<f32>) {
    if let Some(n) = node
        && let Some(to) = unit([n[0] - at[0], n[1] - at[1]]).filter(|_| (n[0] - at[0]).hypot(n[1] - at[1]) > 3.0)
        && to[0] * going[0] + to[1] * going[1] > 0.5
    {
        let blend = [going[0] * (1.0 - STEER) + to[0] * STEER, going[1] * (1.0 - STEER) + to[1] * STEER];
        return (unit(blend).unwrap_or(going), Some(n[2]));
    }
    (right(going, TURN), None)
}

/// The points of a route and how far along it each one is.
#[derive(Debug, Clone, PartialEq)]
pub(super) struct Route {
    points: Vec<[f32; 3]>,
    along: Vec<f32>,
}

impl Route {
    pub(super) fn new(points: Vec<[f32; 3]>) -> Result<Route, String> {
        if points.len() < 2 {
            return Err(format!("a route needs two points or more, it has {}", points.len()));
        }
        let mut along = Vec::with_capacity(points.len());
        let mut sum = 0.0;
        for (i, p) in points.iter().enumerate() {
            if i > 0 {
                let q = points[i - 1];
                sum += ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2)).sqrt();
            }
            along.push(sum);
        }
        Ok(Route { points, along })
    }

    /// One `x y z` a line; `#` begins a remark.
    pub(super) fn parse(text: &str) -> Result<Route, String> {
        let mut points = Vec::new();
        for (n, line) in text.lines().enumerate() {
            let words: Vec<&str> = line.split('#').next().unwrap_or_default().split_whitespace().collect();
            match words.as_slice() {
                [] => {}
                [x, y, z] => {
                    let p = [x, y, z].map(|w| w.parse::<f32>().ok().filter(|v| v.is_finite()));
                    let [Some(x), Some(y), Some(z)] = p else { return Err(format!("route line {}: not three numbers", n + 1)) };
                    points.push([x, y, z]);
                }
                _ => return Err(format!("route line {}: {} words, not x y z", n + 1, words.len())),
            }
        }
        Route::new(points)
    }

    pub(super) fn length(&self) -> f32 {
        self.along.last().copied().unwrap_or_default()
    }

    /// The place `d` metres along (the ends beyond them).
    pub(super) fn at(&self, d: f32) -> [f32; 3] {
        let d = d.clamp(0.0, self.length());
        let i = self.along.partition_point(|&a| a <= d).clamp(1, self.points.len() - 1);
        let (a, b) = (self.points[i - 1], self.points[i]);
        let span = self.along[i] - self.along[i - 1];
        let t = if span > 0.0 { (d - self.along[i - 1]) / span } else { 0.0 };
        std::array::from_fn(|k| a[k] + (b[k] - a[k]) * t)
    }

    /// The camera `d` metres along: above the road, facing the route a little further on.
    pub(super) fn pose(&self, d: f32) -> Pose {
        let here = self.at(d);
        let ahead = self.at(d + AHEAD_M);
        let ahead = if (ahead[0] - here[0]).hypot(ahead[1] - here[1]) > 0.5 { ahead } else { self.at(self.length()) };
        let at = [here[0], here[1], here[2] + LIFT];
        Pose { at, pitch: PITCH, heading: heading(here, ahead), fov: FOV }
    }
}

/// How fast, in metres a second, along a heading: what the title is told, so it loads ahead.
fn velocity(heading: f32, kmh: f32) -> [f32; 3] {
    let w = way(heading);
    let speed = kmh / 3.6;
    [w[0] * speed, w[1] * speed, 0.0]
}

/// A flight under way.
pub(super) struct Flight {
    name: String,
    route: Route,
    kmh: f32,
    began_ms: u128,
    said_ms: u128,
}

impl Flight {
    pub(super) fn new(name: String, route: Route, kmh: f32, now_ms: u128) -> Flight {
        tracing::info!("scene: fly {name} begins: {:.0} m at {kmh:.0} km/h, {} points", route.length(), route.points.len());
        Flight { name, route, kmh, began_ms: now_ms, said_ms: now_ms }
    }

    /// One tick: where the camera is now (the world told to load around it), and whether the flight is over.
    pub(super) fn tick(&mut self, world: &dyn World, now_ms: u128) -> (Pose, bool) {
        let d = self.kmh / 3.6 * (now_ms.saturating_sub(self.began_ms)) as f32 / 1000.0;
        let pose = self.route.pose(d);
        world.focus(pose.at, velocity(pose.heading, self.kmh));
        let over = d >= self.route.length();
        if over {
            tracing::info!("scene: fly {} is over: {:.0} m in {:.1} s", self.name, self.route.length(), (now_ms - self.began_ms) as f32 / 1000.0);
        } else if now_ms - self.said_ms >= SAYS_MS {
            self.said_ms = now_ms;
            let [x, y, z] = pose.at;
            tracing::info!("scene: fly {}: {d:.0} of {:.0} m, at x={x:.1} y={y:.1} z={z:.1}", self.name, self.route.length());
        }
        (pose, over)
    }
}

/// A survey under way.
pub(super) struct Survey {
    path: PathBuf,
    at: [f32; 3],
    going: [f32; 2],
    kmh: f32,
    until_ms: u128,
    last_ms: u128,
    since_point: f32,
    off_road: u32,
    points: Vec<[f32; 3]>,
}

impl Survey {
    pub(super) fn new(world: &dyn World, shots: &Path, name: &str, seconds_ms: u128, kmh: f32, heading: f32, now_ms: u128) -> Survey {
        let player = world.coords(world.player());
        let waypoint = world.waypoint();
        let from = waypoint.unwrap_or(player);
        let at = world.road_node(from).unwrap_or(from);
        if let Some(w) = waypoint {
            tracing::info!("scene: survey {name}: from the map's waypoint at x={:.1} y={:.1}", w[0], w[1]);
        }
        let path = shots.join(format!("{name}.route"));
        tracing::info!("scene: survey {name} begins at x={:.1} y={:.1} z={:.1}, heading {heading}, {kmh} km/h, into {}", at[0], at[1], at[2], path.display());
        Survey { path, at, going: way(heading), kmh, until_ms: now_ms + seconds_ms, last_ms: now_ms, since_point: 0.0, off_road: 0, points: vec![at] }
    }

    /// One tick: where the camera is now, and, once the time is up, how writing the route went.
    pub(super) fn tick(&mut self, world: &dyn World, now_ms: u128) -> (Pose, Option<Result<(), String>>) {
        let dt = (now_ms.saturating_sub(self.last_ms) as f32 / 1000.0).min(0.1);
        self.last_ms = now_ms;
        let look = [self.at[0] + self.going[0] * LOOK_M, self.at[1] + self.going[1] * LOOK_M, self.at[2]];
        let (going, road_z) = steer(self.at, self.going, world.road_node(look));
        self.going = going;
        let step = self.kmh / 3.6 * dt;
        self.at[0] += going[0] * step;
        self.at[1] += going[1] * step;
        match road_z {
            Some(z) => self.at[2] += (z - self.at[2]) * 0.2,
            None => self.off_road += 1,
        }
        self.since_point += step;
        if self.since_point >= EVERY_M {
            self.since_point = 0.0;
            self.points.push(self.at);
        }
        let ahead = [self.at[0] + going[0], self.at[1] + going[1], self.at[2]];
        let pose = Pose { at: [self.at[0], self.at[1], self.at[2] + LIFT], pitch: PITCH, heading: heading(self.at, ahead), fov: FOV };
        world.focus(pose.at, velocity(pose.heading, self.kmh));
        if now_ms < self.until_ms {
            return (pose, None);
        }
        self.points.push(self.at);
        let text: String = self.points.iter().map(|p| format!("{:.2} {:.2} {:.2}\n", p[0], p[1], p[2])).collect();
        let length = Route::new(self.points.clone()).map_or(0.0, |r| r.length());
        let written = std::fs::write(&self.path, text).map_err(|e| format!("survey: {} not written: {e}", self.path.display()));
        tracing::info!("scene: survey over: {} points, {length:.0} m, {} ticks without road ahead, {}", self.points.len(), self.off_road, self.path.display());
        (pose, Some(written))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(a: f32, b: f32) -> bool {
        (a - b).abs() < 1e-3
    }

    #[test]
    fn a_survey_begins_at_the_waypoint_if_there_is_one() {
        let world = super::super::world::Fake::default();
        world.at.set([10.0, 20.0, 3.0]);
        let shots = std::env::temp_dir();
        assert_eq!(Survey::new(&world, &shots, "a", 1000, 60.0, 0.0, 0).at, [10.0, 20.0, 3.0]);
        world.waypoint.set(Some([500.0, -40.0, 0.0]));
        assert_eq!(Survey::new(&world, &shots, "a", 1000, 60.0, 0.0, 0).at, [500.0, -40.0, 0.0]);
    }

    #[test]
    fn headings_are_from_north_towards_west() {
        assert!(near(heading([0.0; 3], [0.0, 10.0, 0.0]), 0.0));
        assert!(near(heading([0.0; 3], [-10.0, 0.0, 0.0]), 90.0));
        assert!(near(heading([0.0; 3], [10.0, 0.0, 0.0]), -90.0));
        for h in [0.0f32, 45.0, 90.0, -135.0] {
            let w = way(h);
            assert!(near(heading([0.0; 3], [w[0], w[1], 0.0]), h), "{h}");
        }
    }

    #[test]
    fn a_route_is_followed_by_distance_and_held_at_its_ends() {
        let route = Route::parse("# a corner\n0 0 2\n0 100 2\n\n100 100 4 # up a little\n").unwrap();
        assert!((route.length() - 200.02).abs() < 1e-2, "{}", route.length());
        assert_eq!(route.at(-5.0), [0.0, 0.0, 2.0]);
        assert_eq!(route.at(50.0), [0.0, 50.0, 2.0]);
        assert_eq!(route.at(1e6), [100.0, 100.0, 4.0]);
        let pose = route.pose(50.0);
        assert_eq!(pose.at, [0.0, 50.0, 2.0 + LIFT]);
        assert!(near(pose.heading, 0.0));
        // Near the corner it already looks round it.
        assert!(route.pose(95.0).heading < -30.0);
    }

    #[test]
    fn a_route_needs_two_good_points() {
        assert!(Route::parse("1 2 3\n").is_err());
        assert!(Route::parse("1 2 3\n4 5\n").is_err());
        assert!(Route::parse("1 2 3\n4 5 nan\n").is_err());
    }

    #[test]
    fn a_survey_turns_towards_a_road_ahead_and_right_without_one() {
        let north = [0.0, 1.0];
        let (going, z) = steer([0.0; 3], north, Some([10.0, 30.0, 7.0]));
        assert_eq!(z, Some(7.0));
        assert!(going[0] > 0.0 && going[1] > 0.9, "{going:?}");
        // Behind or beside is no road ahead: it turns right (east, from north).
        for node in [None, Some([0.0, -30.0, 0.0]), Some([30.0, 0.0, 0.0])] {
            let (going, z) = steer([0.0; 3], north, node);
            assert_eq!(z, None);
            assert!(near(heading([0.0; 3], [going[0], going[1], 0.0]), -TURN), "{going:?}");
        }
    }

    #[test]
    fn the_title_is_told_the_speed_along_the_heading() {
        let v = velocity(90.0, 36.0);
        assert!(near(v[0], -10.0) && near(v[1], 0.0) && v[2] == 0.0);
    }
}

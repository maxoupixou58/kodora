//! A simulated laser scanner (lidar): rays cast from where it is on the
//! robot.

use std::f64::consts::{PI, TAU};

use kodora_core::msgs::LaserScan;

use crate::geometry::Point;
use crate::look::Frame3;
use crate::rng::Rng;
use crate::world::World;

/// The settings of the simulated lidar.
#[derive(Debug, Clone, PartialEq)]
pub struct LidarConfig {
    /// Number of measures per turn.
    pub rays: usize,
    /// Closer distances are reported as `range_min` (meters).
    pub range_min: f64,
    /// Farther obstacles are not seen (meters).
    pub range_max: f64,
    /// Angle covered by the rays, in radians (2π: all around).
    pub field_of_view: f64,
    /// Standard deviation of the noise added to each distance (meters).
    pub noise: f64,
    /// Standard deviation of the noise that grows with the distance, as a
    /// fraction of it (0.01: 1 %), added to `noise`.
    pub noise_relative: f64,
    /// Turns per second (Hz).
    pub rate: f64,
}

impl Default for LidarConfig {
    fn default() -> Self {
        Self {
            rays: 180,
            range_min: 0.05,
            range_max: 6.0,
            field_of_view: TAU,
            noise: 0.01,
            noise_relative: 0.0,
            rate: 10.0,
        }
    }
}

/// A lidar on the robot: its settings, and where it is in the robot's
/// frame (x forward, y to the left, from the point the robot turns around).
#[derive(Debug, Clone, PartialEq)]
pub struct LidarMount {
    pub config: LidarConfig,
    pub at: Point,
    /// Where its angle 0 points, from the robot's front (radians).
    pub yaw: f64,
    /// On a servo (a turret): the turnings of the simulation's servos that
    /// move it, the outer one first, and its frame as the robot was built
    /// (`at` and `yaw` in 3D). Empty: it stays where it is.
    pub moved_by: Vec<usize>,
    pub frame: Frame3,
}

impl Default for LidarMount {
    fn default() -> Self {
        Self {
            config: LidarConfig::default(),
            at: Point::default(),
            yaw: 0.0,
            moved_by: Vec::new(),
            frame: Frame3::default(),
        }
    }
}

impl LidarConfig {
    /// The angles of the first and last rays, in radians.
    pub fn angle_range(&self) -> (f64, f64) {
        if self.rays < 2 {
            (0.0, 0.0)
        } else if self.field_of_view >= TAU - 1e-9 {
            // All around: the last ray stops one step before the first.
            let step = TAU / self.rays as f64;
            (-PI, -PI + (self.rays - 1) as f64 * step)
        } else {
            (-self.field_of_view / 2.0, self.field_of_view / 2.0)
        }
    }

    /// Measures the distances around a lidar at `position`, heading `yaw`.
    /// With `rng`, noise is added.
    pub fn scan(
        &self,
        world: &World,
        position: Point,
        yaw: f64,
        rng: Option<&mut Rng>,
    ) -> LaserScan {
        let (angle_min, angle_max) = self.angle_range();
        let mut scan = LaserScan {
            angle_min,
            angle_max,
            range_min: self.range_min,
            range_max: self.range_max,
            ranges: vec![0.0; self.rays],
        };
        // `Option<&mut Rng>` can only be used once; `as_deref_mut` lets us
        // borrow it again on every loop turn.
        let mut rng = rng;
        for index in 0..self.rays {
            let direction = Point::from_angle(yaw + scan.angle(index));
            scan.ranges[index] = match world.ray_hit(position, direction, self.range_max) {
                None => f64::INFINITY,
                Some(distance) => {
                    let deviation = self.noise + self.noise_relative * distance;
                    let noise = rng.as_deref_mut().map_or(0.0, |rng| rng.normal(deviation));
                    (distance + noise).max(self.range_min)
                }
            };
        }
        scan
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64, tolerance: f64) -> bool {
        (a - b).abs() < tolerance
    }

    #[test]
    fn full_turn_angles() {
        let (min, max) = LidarConfig::default().angle_range();
        assert!(close(min, -PI, 1e-12));
        assert!(close(max, PI - TAU / 180.0, 1e-12));
        let narrow = LidarConfig {
            rays: 5,
            field_of_view: 1.0,
            ..LidarConfig::default()
        };
        assert_eq!(narrow.angle_range(), (-0.5, 0.5));
    }

    #[test]
    fn sees_the_walls_around() {
        let world = World::empty(6.0, 4.0);
        let lidar = LidarConfig {
            rays: 4, // behind, right, ahead, left
            ..LidarConfig::default()
        };
        let scan = lidar.scan(&world, Point::new(1.0, 2.0), 0.0, None);
        let expected = [1.0, 2.0, 5.0, 2.0];
        for (range, expected) in scan.ranges.iter().zip(expected) {
            assert!(close(*range, expected, 1e-9), "{:?}", scan.ranges);
        }
    }

    #[test]
    fn far_walls_are_not_seen_and_noise_is_small() {
        let world = World::empty(10.0, 4.0);
        let lidar = LidarConfig {
            rays: 4,
            range_max: 5.0,
            ..LidarConfig::default()
        };
        let mut rng = Rng::new(1);
        let scan = lidar.scan(&world, Point::new(1.0, 2.0), 0.0, Some(&mut rng));
        assert_eq!(scan.ranges[2], f64::INFINITY);
        assert!(close(scan.ranges[0], 1.0, 0.05));
        assert_ne!(scan.ranges[0], 1.0);
    }

    #[test]
    fn relative_noise_grows_with_the_distance() {
        let world = World::empty(20.0, 4.0);
        let lidar = LidarConfig {
            rays: 4, // behind (1 m), right, ahead (19 m), left
            range_max: 25.0,
            noise: 0.0,
            noise_relative: 0.01,
            ..LidarConfig::default()
        };
        let mut rng = Rng::new(7);
        let (mut near, mut far) = (0.0_f64, 0.0_f64);
        for _ in 0..200 {
            let scan = lidar.scan(&world, Point::new(1.0, 2.0), 0.0, Some(&mut rng));
            near = near.max((scan.ranges[0] - 1.0).abs());
            far = far.max((scan.ranges[2] - 19.0).abs());
        }
        assert!(near < 0.05 && far > 0.1, "near {near}, far {far}");
    }
}

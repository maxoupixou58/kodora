//! A simulated laser scanner (lidar): rays cast from the robot's center.

use std::f64::consts::{PI, TAU};

use kodora_core::msgs::LaserScan;

use crate::geometry::Point;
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
}

impl Default for LidarConfig {
    fn default() -> Self {
        Self {
            rays: 180,
            range_min: 0.05,
            range_max: 6.0,
            field_of_view: TAU,
            noise: 0.01,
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

    /// Measures the distances around a robot at `position`, heading `yaw`.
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
                    let noise = rng.as_deref_mut().map_or(0.0, |rng| rng.normal(self.noise));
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
}

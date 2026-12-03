//! What Navette needs to know about the camera, and the duck does not hand it ready-made.
//!
//! Navette's core takes three things the robot must supply (`navette-core`'s `geometry.rs` states
//! the frames): a viewing ray per mask pixel, "up" expressed in the camera frame, and the camera's
//! height above the floor. Upstream, the Python runtime gets the rays from OpenCV and the attitude
//! from the Mini's IMU and kinematics; here they come from:
//!
//! - **the rays** — [`FloorIntrinsics`], which `mediad` sends with every mask already scaled to the
//!   mask's pixels. Undistorted with the Brown–Conrady model OpenCV calibrates (`k1 k2 p1 p2 k3`),
//!   by the fixed-point iteration `cv2.undistortPoints` uses, once per intrinsics.
//! - **up** — the trunk's measured gravity (`robot.state.safety.gravity`), rotated into the camera
//!   by the head chain's forward kinematics at the measured head joints
//!   ([`HeadFk::camera_in_trunk_cv2`]).
//! - **the height** — the trunk's height above the floor (contact odometry's z), plus the camera's
//!   position in the trunk measured along that same up: `kinematics::tof::Reprojector` puts the
//!   ToF sensor above the floor exactly this way, and a trunk leaning forward lowers the head.
//!
//! Frames, once: the camera frame is OpenCV's (x right, y down, z along the optical axis), as
//! `FramesState::camera` and Navette both speak it. A mask pixel's centre is at integer `(u, v)`
//! in the intrinsics' coordinates and its lower edge at `v + 0.5` — the same as Navette's
//! `mask_rays(dv=0.5)`, so "the lowest pixel of an obstacle is where it touches the floor" holds.

use duck_ipc_proto::FloorIntrinsics;
use kinematics::head::HeadFk;
use navette_core::geometry::Vec3;

/// Fixed-point iterations of the undistortion. OpenCV's default is 5; Navette asks for 50 because
/// its lens is strongly rational. Brown–Conrady on the duck's lens converges to well under a
/// hundredth of a pixel in 20, at the image corners too, and this runs once per intrinsics.
const UNDISTORT_ITERATIONS: usize = 20;

/// A gravity shorter than this (in g) is not a measurement to level anything by: an IMU that has
/// not converged, or a daemon that predates the field and sends zeros.
const MIN_GRAVITY: f64 = 0.5;

/// A camera intrinsics model, in a mask's own pixels.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Lens {
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    /// `k1 k2 p1 p2 k3`; zeros for coefficients the calibration does not carry.
    pub d: [f64; 5],
}

impl Lens {
    /// `None` for intrinsics nothing can be projected with: a focal length that is not a positive
    /// number. Coefficients past the fifth (a rational model) are dropped, and say so once.
    pub fn of(k: &FloorIntrinsics) -> Option<Self> {
        let ok = |f: f64| f.is_finite() && f > 0.0;
        if !(ok(k.fx) && ok(k.fy) && k.cx.is_finite() && k.cy.is_finite()) {
            return None;
        }
        if k.distortion.iter().any(|c| !c.is_finite()) {
            return None;
        }
        let mut d = [0.0; 5];
        for (slot, c) in d.iter_mut().zip(&k.distortion) {
            *slot = *c;
        }
        Some(Self {
            fx: k.fx,
            fy: k.fy,
            cx: k.cx,
            cy: k.cy,
            d,
        })
    }

    /// Normalised distorted coordinates of an undistorted direction `(x, y, 1)` — the forward
    /// model, for tests and for checking the inverse.
    #[cfg(test)]
    pub fn distort(&self, x: f64, y: f64) -> [f64; 2] {
        let [k1, k2, p1, p2, k3] = self.d;
        let r2 = x * x + y * y;
        let radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3));
        [
            x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x),
            y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y,
        ]
    }

    /// The viewing ray through pixel `(u, v)`, camera frame, `z = 1`.
    pub fn ray(&self, u: f64, v: f64) -> Vec3 {
        let [k1, k2, p1, p2, k3] = self.d;
        let x0 = (u - self.cx) / self.fx;
        let y0 = (v - self.cy) / self.fy;
        let (mut x, mut y) = (x0, y0);
        for _ in 0..UNDISTORT_ITERATIONS {
            let r2 = x * x + y * y;
            let icdist = 1.0 / (1.0 + r2 * (k1 + r2 * (k2 + r2 * k3)));
            let dx = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
            let dy = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
            x = (x0 - dx) * icdist;
            y = (y0 - dy) * icdist;
        }
        [x, y, 1.0]
    }

    /// One ray per pixel of a `width × height` mask, row-major, through each pixel's centre moved
    /// down by `dv` pixels (0: the centre, 0.5: the lower edge).
    pub fn mask_rays(&self, width: usize, height: usize, dv: f64) -> Vec<Vec3> {
        let mut rays = Vec::with_capacity(width * height);
        for v in 0..height {
            for u in 0..width {
                rays.push(self.ray(u as f64, v as f64 + dv));
            }
        }
        rays
    }
}

/// Where the camera is and which way it looks, relative to the floor.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Attitude {
    /// World up in the camera frame, unit length.
    pub up_c: Vec3,
    /// Camera height above the floor, metres.
    pub cam_h: f64,
    /// The optical axis's heading in the trunk frame, radians, 0 straight ahead, positive left:
    /// what Navette adds to the trunk's heading to get the scan's.
    pub heading: f64,
    /// The camera's horizontal position in the trunk frame, `[forward, left]`, metres: where its
    /// scan is measured from.
    pub foot: [f64; 2],
}

/// The camera's attitude at measured head joints `[neck_pitch, head_pitch, head_yaw, head_roll]`,
/// trunk gravity (trunk frame, any length, upright ≈ `[0, 0, -1]`) and trunk height above the
/// floor. `None` when there is no usable "up" or the camera is not above the floor.
pub fn attitude(
    fk: &HeadFk,
    head: [f64; 4],
    gravity: [f64; 3],
    trunk_height_m: f64,
) -> Option<Attitude> {
    let n = (gravity[0] * gravity[0] + gravity[1] * gravity[1] + gravity[2] * gravity[2]).sqrt();
    if !(n.is_finite() && n >= MIN_GRAVITY) {
        return None;
    }
    let up_trunk = [-gravity[0] / n, -gravity[1] / n, -gravity[2] / n];
    let cam = fk.camera_in_trunk_cv2(head);
    // The pose's quaternion takes camera-frame vectors into the trunk; its conjugate the other way.
    let up_c = cam.quat.conjugate().rotate(up_trunk);
    let cam_h = trunk_height_m
        + up_trunk[0] * cam.pos[0]
        + up_trunk[1] * cam.pos[1]
        + up_trunk[2] * cam.pos[2];
    let axis = cam.quat.rotate([0.0, 0.0, 1.0]);
    let heading = axis[1].atan2(axis[0]);
    let ok = cam_h.is_finite() && cam_h > 0.0 && heading.is_finite();
    ok.then_some(Attitude {
        up_c,
        cam_h,
        heading,
        foot: [cam.pos[0], cam.pos[1]],
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use navette_core::geometry::{rays_to_floor, up_from_pitch};
    use navette_core::scan::{FreeSpace, ScanParams};

    fn lens(d: [f64; 5]) -> Lens {
        Lens {
            fx: 160.0,
            fy: 160.0,
            cx: 159.5,
            cy: 95.5,
            d,
        }
    }

    /// The task's anchor: a camera at height h pitched down by p, no distortion — the ray through
    /// the principal point lands h / tan(p) ahead, and a pixel to the right lands to the right
    /// (negative y, Navette's y is left). Every sign of the ray convention at once.
    #[test]
    fn the_principal_ray_lands_h_over_tan_pitch_ahead() {
        let l = lens([0.0; 5]);
        let (h, pitch) = (0.25, 20.0f64);
        let centre = l.ray(l.cx, l.cy);
        let p = rays_to_floor(&[centre], &up_from_pitch(pitch), h)[0];
        assert!((p[0] - h / pitch.to_radians().tan()).abs() < 1e-9, "{p:?}");
        assert!(p[1].abs() < 1e-9);
        let right = rays_to_floor(&[l.ray(l.cx + 50.0, l.cy)], &up_from_pitch(pitch), h)[0];
        assert!(
            right[1] < 0.0,
            "a pixel right of centre lands left: {right:?}"
        );
        // The lower edge of a pixel below centre lands nearer than its centre.
        let below = rays_to_floor(
            &[l.ray(l.cx, l.cy + 30.0), l.ray(l.cx, l.cy + 30.5)],
            &up_from_pitch(pitch),
            h,
        );
        assert!(below[1][0] < below[0][0]);
    }

    /// Undistortion inverts the forward model it claims to: a pixel distorted from a known
    /// direction comes back to that direction, at the corner of a mask with a strong barrel lens —
    /// where too few iterations leave it visibly off.
    #[test]
    fn undistortion_inverts_brown_conrady() {
        let l = lens([-0.32, 0.12, 0.001, -0.0008, -0.02]);
        for (x, y) in [(0.0, 0.0), (0.3, -0.2), (-0.8, 0.5), (0.9, 0.55)] {
            let [xd, yd] = l.distort(x, y);
            let u = l.fx * xd + l.cx;
            let v = l.fy * yd + l.cy;
            let r = l.ray(u, v);
            assert!(
                (r[0] - x).abs() < 1e-4 && (r[1] - y).abs() < 1e-4,
                "({x}, {y}) came back as {r:?}"
            );
        }
    }

    #[test]
    fn unusable_intrinsics_are_refused() {
        let mut k = FloorIntrinsics {
            fx: 160.0,
            fy: 160.0,
            cx: 160.0,
            cy: 96.0,
            distortion: vec![0.1, 0.0],
        };
        assert_eq!(Lens::of(&k).unwrap().d, [0.1, 0.0, 0.0, 0.0, 0.0]);
        k.fx = 0.0;
        assert!(Lens::of(&k).is_none());
    }

    /// Up is where gravity says, in the camera: an upright robot with its head pitched down has
    /// "up" pointing towards the top of the picture (−y) and back towards the camera (−z); a trunk
    /// leaning forward lowers the camera; no gravity is no attitude.
    #[test]
    fn up_and_height_follow_the_head_and_the_trunk() {
        let fk = HeadFk::alpha();
        let level = attitude(&fk, [0.0; 4], [0.0, 0.0, -1.0], 0.2).unwrap();
        let down = attitude(&fk, [0.0, 0.4, 0.0, 0.0], [0.0, 0.0, -1.0], 0.2).unwrap();
        assert!(
            level.up_c[1] < -0.9,
            "level head: up is −y, {:?}",
            level.up_c
        );
        assert!(
            down.up_c[2] < level.up_c[2] - 0.2,
            "pitched down, the optical axis points away from up: {:?} vs {:?}",
            down.up_c,
            level.up_c
        );
        let n = down.up_c.iter().map(|c| c * c).sum::<f64>().sqrt();
        assert!((n - 1.0).abs() < 1e-9);
        let cam = fk.camera_in_trunk_cv2([0.0; 4]);
        assert!((level.cam_h - (0.2 + cam.pos[2])).abs() < 1e-9);
        assert!(
            level.heading.abs() < 0.05,
            "the camera looks ahead: {}",
            level.heading
        );
        let lean = 0.2f64;
        let leaning = attitude(&fk, [0.0; 4], [lean.sin(), 0.0, -lean.cos()], 0.2).unwrap();
        assert!(
            leaning.cam_h < level.cam_h,
            "the trunk leaning forward lowers a camera ahead of and above its origin"
        );
        assert!(attitude(&fk, [0.0; 4], [0.0; 3], 0.2).is_none());
        let yawed = attitude(&fk, [0.0, 0.0, 0.5, 0.0], [0.0, 0.0, -1.0], 0.2).unwrap();
        assert!(yawed.heading > 0.3, "head yawed left: {}", yawed.heading);
    }

    /// The whole chain, through Navette: the duck's own head kinematics looking down, a mask
    /// synthesised from a wall across the floor at 0.8 m ahead of the camera, and the scan finds the
    /// wall there, straight ahead. A wrong sign anywhere — rays, up, height — puts it elsewhere or
    /// nowhere.
    #[test]
    fn a_wall_ahead_is_found_where_it_is() {
        let fk = HeadFk::alpha();
        let att = attitude(&fk, [0.0, 0.5, 0.0, 0.0], [0.0, 0.0, -1.0], 0.2).unwrap();
        let (w, h) = (160usize, 96usize);
        let l = Lens {
            fx: 90.0,
            fy: 90.0,
            cx: 79.5,
            cy: 47.5,
            d: [0.0; 5],
        };
        let rays = l.mask_rays(w, h, 0.0);
        let low = l.mask_rays(w, h, 0.5);
        let wall = 0.8;
        // Floor where the pixel's centre ray meets the floor before the wall.
        let pts = rays_to_floor(&rays, &att.up_c, att.cam_h);
        let floor: Vec<bool> = pts
            .iter()
            .map(|p| p[0].is_finite() && p[0] < wall)
            .collect();
        assert!(floor.iter().any(|&f| f) && floor.iter().any(|&f| !f));
        let mut fs = FreeSpace::new(rays, low, (h, w), ScanParams::default()).unwrap();
        let scan = fs.scan(&floor, &att.up_c, att.cam_h).unwrap();
        let ahead = scan.bearing_deg.iter().position(|b| b.abs() < 1.5).unwrap();
        assert!(scan.seen[ahead]);
        assert!(
            (scan.obstacle[ahead] - wall).abs() < 0.03,
            "the wall at {wall} m reads {}",
            scan.obstacle[ahead]
        );
    }
}

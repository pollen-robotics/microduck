//! Sole anchor points for the contact odometry, in each foot's site frame
//! (X front/back, Y left/right, Z up), metres.
//!
//! GENERATED from microduck_rl `scripts/odom_anchor_sets.json` (itself written by
//! `scripts/odom_anchor_points.py` from `src/mjlab_microduck/robot/microduck/scene.xml`) — do not edit.
//!
//! Regenerated 2026-12-11 on the final-CAD model (microduck_rl 877e19a7): the `*_foot` site now
//! lies flat on the sole, where the October model's was rolled 5° about x, so the previous points
//! were up to 2.6 mm off the sole and two of the sixteen missed it. The site in
//! `kinematics/assets/alpha/robot_walk.xml` is that same new site. The footstep policy is trained
//! against exactly these points (`footsteps.py`, `ODOM_ANCHOR_SET`): a copy of the JSON is in
//! `tests/fixtures/`, and `anchors_are_the_training_sides` pins this file to it.

/// A named set of candidate contact points, one list per foot.
pub struct AnchorSet {
    pub name: &'static str,
    pub left: &'static [[f64; 3]],
    pub right: &'static [[f64; 3]],
}

impl AnchorSet {
    /// Points for foot 0 (left) or 1 (right).
    pub fn foot(&self, foot: usize) -> &'static [[f64; 3]] {
        if foot == 0 { self.left } else { self.right }
    }
}

/// Legacy: the v1.5 sole bbox on the site's Z = 0 plane, both feet alike.
pub const V15: AnchorSet = AnchorSet {
    name: "v15",
    left: &[
        [0.027000, 0.020600, 0.000000],
        [0.027000, -0.020600, 0.000000],
        [-0.027000, -0.020600, 0.000000],
        [-0.027000, 0.020600, 0.000000],
    ],
    right: &[
        [0.027000, 0.020600, 0.000000],
        [0.027000, -0.020600, 0.000000],
        [-0.027000, -0.020600, 0.000000],
        [-0.027000, 0.020600, 0.000000],
    ],
};

/// The four corners of the sole's flat contact patch, on the mesh.
pub const ALPHA4: AnchorSet = AnchorSet {
    name: "alpha4",
    left: &[
        [0.024470, 0.012752, 0.000325],
        [0.024066, -0.012460, 0.000374],
        [-0.011076, -0.013197, 0.000375],
        [-0.011480, 0.013489, 0.000340],
    ],
    right: &[
        [0.024066, 0.012460, 0.000374],
        [0.024470, -0.012752, 0.000326],
        [-0.011480, -0.013489, 0.000340],
        [-0.011076, 0.013197, 0.000375],
    ],
};

/// A 4x4 grid over the whole footprint (bevels included), on the mesh.
pub const ALPHA16: AnchorSet = AnchorSet {
    name: "alpha16",
    left: &[
        [-0.018300, -0.018938, 0.007754],
        [-0.001500, -0.019088, 0.002719],
        [0.015500, -0.019088, 0.003302],
        [0.031699, -0.018489, 0.006996],
        [-0.018500, -0.006364, 0.003345],
        [-0.001500, -0.006364, 0.000001],
        [0.015500, -0.006364, 0.000025],
        [0.032500, -0.006364, 0.003314],
        [-0.018500, 0.006361, 0.003138],
        [-0.001500, 0.006361, -0.000001],
        [0.015500, 0.006361, -0.000025],
        [0.032500, 0.006361, 0.003113],
        [-0.018300, 0.018935, 0.006707],
        [-0.001500, 0.019085, 0.002697],
        [0.015500, 0.019085, 0.003080],
        [0.031699, 0.018486, 0.006201],
    ],
    right: &[
        [-0.018300, -0.018935, 0.006485],
        [-0.001500, -0.019085, 0.002692],
        [0.015500, -0.019085, 0.003084],
        [0.031699, -0.018486, 0.006290],
        [-0.018500, -0.006361, 0.003141],
        [-0.001500, -0.006361, -0.000001],
        [0.015500, -0.006361, -0.000025],
        [0.032500, -0.006361, 0.003110],
        [-0.018500, 0.006364, 0.003343],
        [-0.001500, 0.006364, 0.000001],
        [0.015500, 0.006364, 0.000025],
        [0.032500, 0.006364, 0.003315],
        [-0.018300, 0.018938, 0.007712],
        [-0.001500, 0.019088, 0.002720],
        [0.015500, 0.019088, 0.003296],
        [0.031699, 0.018489, 0.007009],
    ],
};

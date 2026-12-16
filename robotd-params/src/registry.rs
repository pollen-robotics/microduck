//! The machine-readable index of every key in `robotd.toml` — what an editor needs to know.
//!
//! [`Params`] and its `Default` impls are the truth about *values*; what they cannot carry at
//! runtime is the part a human-facing editor needs — a one-line description, what kind of value
//! a key takes, which named choices an enum offers. That is this table.
//!
//! **A table this shape usually drifts, so its completeness is a test, not a hope**:
//! [`tests::the_registry_covers_every_key_exactly`] serializes `Params::default()` and walks the
//! key tree — every leaf must appear here and nothing else may. Add a section to [`Params`] and
//! the build stays green but the test names the keys the registry is missing; the editor can
//! never silently not know about a setting. (The same trick that pins `deploy/robotd.toml` to
//! the defaults.)
//!
//! The one-line docs are deliberately *short* — the full reasoning lives in the doc comments on
//! [`Params`] and in the shipped `deploy/robotd.toml`, and an editor's footer is not the place
//! for four paragraphs on voltage adaptation.

/// What kind of value a key takes — what an editor should offer for it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// On or off. Toggle.
    Bool,
    /// On, off, or absent-meaning-auto (`Option<bool>` — e.g. pet detection resolves per
    /// mode when unset). Cycle through the three.
    TriBool,
    /// A whole number.
    Integer,
    /// A fractional number.
    Float,
    /// A fractional number, or absent meaning "resolved per mode / measured / default".
    OptionalFloat,
    /// A whole number, or absent meaning "follows something else" — `media.bitrate` follows
    /// the quality. Editors show what it resolves to.
    OptionalInteger,
    /// One of a fixed set of names.
    Choice(&'static [&'static str]),
    /// Free text (an ALSA device, a socket path...).
    Text,
    /// A filesystem path, or absent meaning this robot's own copy; the literal `"none"`
    /// disables the slot outright.
    OptionalPath,
    /// A list of whole numbers, edited as comma-separated text ("4, 5, 9").
    IntegerList,
    /// A **repeating table** — `[[policy.skill]]` — rather than a single value.
    ///
    /// Listed here and not editable in place. Not an oversight and not laziness: every other
    /// kind is one value with one cursor position, and a repeating table is a list a person adds
    /// to, removes from and reorders. Rendering that inside a key/value editor would be a worse
    /// tool than the commands that already do it — `robotctl policy` — which the doc line points
    /// at.
    ///
    /// It is *in* the registry so the completeness test keeps meaning what it says: a section
    /// this editor cannot edit is still a section it must know exists, or the next repeating
    /// table added to `Params` goes unnoticed.
    Table,
    /// A **nested table of related values** — `[media.intrinsics]` — written by a tool rather
    /// than typed.
    ///
    /// Distinct from [`Kind::Table`], which is a repeating one, and distinct from every scalar
    /// kind for the same reason as that: it has no single cursor position. It is also not a thing
    /// anybody should type — six numbers from a calibration, where a typo produces a plausible
    /// wrong answer rather than an error — so the editor lists it and says what writes it.
    ///
    /// The string is a TOML body for the table, and it earns its place in the type rather than in
    /// a comment: the completeness test uses it to prove the key parses, so a record whose fields
    /// are renamed under it fails here instead of at a robot's next boot.
    Record(&'static str),
}

/// One key of `robotd.toml`.
#[derive(Debug, Clone, Copy)]
pub struct Entry {
    /// `section.key`, exactly as serde spells it.
    pub key: &'static str,
    pub kind: Kind,
    /// One line, for an editor's footer. The paragraph lives on the struct field.
    pub doc: &'static str,
    /// A *feature switch* — the handful of keys someone opens an editor to flip, as opposed
    /// to tuning they should read the full docs before touching. Editors list these first.
    pub feature: bool,
}

const fn entry(key: &'static str, kind: Kind, doc: &'static str) -> Entry {
    Entry {
        key,
        kind,
        doc,
        feature: false,
    }
}

const fn feature(key: &'static str, kind: Kind, doc: &'static str) -> Entry {
    Entry {
        key,
        kind,
        doc,
        feature: true,
    }
}

/// Every key, grouped by section, sections in the shipped file's order.
pub const REGISTRY: &[Entry] = &[
    // ── [board] ──────────────────────────────────────────────────────────────
    entry(
        "board.version",
        Kind::Choice(crate::board::BOARD_LABELS),
        "Which electronic board this robot is built on — set when it is provisioned",
    ),
    // ── [bus] ────────────────────────────────────────────────────────────────
    entry("bus.port", Kind::Text, "Dynamixel serial port device"),
    // Not a feature switch, though it is a `Bool`: the front page is "what does this robot
    // do", and this is "what does this robot's firmware understand". It belongs beside the
    // serial port, with the other thing you set once per board and then forget.
    entry(
        "bus.fast_sync_read",
        Kind::Bool,
        "Read the bus with fast sync read — needs XL330 firmware v46+",
    ),
    entry(
        "bus.impact_guard",
        Kind::Bool,
        "Impact guard on V3 and V4 servos; off = factory firmware with Current Limit only",
    ),
    feature(
        "bus.battery_voltage_based_pwm_limit",
        Kind::Bool,
        "Cap motor PWM so the motors see ~6 V whatever the battery charge",
    ),
    entry(
        "bus.impact_guard_v_min",
        Kind::Integer,
        "Impact guard: an impact counts only above this speed toward the goal, rad/s",
    ),
    entry(
        "bus.impact_guard_brake_ms",
        Kind::Integer,
        "Impact guard: brake time after an impact, ms",
    ),
    entry(
        "bus.impact_guard_decel",
        Kind::Integer,
        "Impact guard: deceleration that counts as an impact, rad/s²",
    ),
    entry(
        "bus.impact_guard_i_hold_ma",
        Kind::Integer,
        "Impact guard: current allowed after the brake until the goal comes back, mA",
    ),
    entry(
        "bus.impact_guard_v_fast",
        Kind::Integer,
        "Impact guard: speed where the PWM limit reaches impact_guard_pwm_fast, rad/s",
    ),
    entry(
        "bus.impact_guard_pwm_fast",
        Kind::Integer,
        "Impact guard: PWM limit at speed, % of PWM Limit",
    ),
    // ── [control] ────────────────────────────────────────────────────────────
    entry("control.hz", Kind::Integer, "Control loop rate"),
    entry(
        "control.cmd_alpha",
        Kind::Float,
        "EMA smoothing on stick twist, 1.0 = pass-through",
    ),
    entry(
        "control.head_alpha",
        Kind::Float,
        "EMA smoothing on head targets, 1.0 = pass-through",
    ),
    entry(
        "control.publish_velocity_and_load",
        Kind::Bool,
        "Put measured joint velocity and load on the state stream",
    ),
    // ── [update_gate] ────────────────────────────────────────────────────────
    entry(
        "update_gate.min_achieved_hz",
        Kind::Float,
        "Loop rate below which an update is refused as unhealthy",
    ),
    entry(
        "update_gate.stall_periods",
        Kind::Integer,
        "Periods with no tick at all before the loop counts as wedged",
    ),
    entry(
        "update_gate.max_consecutive_errors",
        Kind::Integer,
        "Consecutive bus read failures before reporting unhealthy",
    ),
    entry(
        "update_gate.boot_deadline_s",
        Kind::Integer,
        "Seconds after boot by which the boot check decides (20–300)",
    ),
    entry(
        "update_gate.auto_rollback",
        Kind::Bool,
        "Revert a release that fails its gate or its boot, unasked — default off",
    ),
    // ── [policy] ─────────────────────────────────────────────────────────────
    feature(
        "policy.enabled",
        Kind::Bool,
        "Load policies at all — off holds the pose and stays healthy (bench)",
    ),
    feature(
        "policy.mode",
        Kind::Choice(&["walk", "roller"]),
        "Legs or the roller: picks policies and tuning. `robot.setMode` switches it live; this \
         is the mode a reboot comes back in",
    ),
    entry(
        "policy.skill",
        Kind::Table,
        "One-shot skills, in priority order — add and remove with `robotctl policy`",
    ),
    entry(
        "policy.walk",
        Kind::OptionalPath,
        "Walking policy; unset = this robot's own",
    ),
    entry(
        "policy.stand",
        Kind::OptionalPath,
        "Standing policy; unset = this robot's own",
    ),
    entry(
        "policy.sitstand",
        Kind::OptionalPath,
        "Sit/stand policy; sit toggle and shutdown sit need it",
    ),
    entry(
        "policy.ground_pick",
        Kind::OptionalPath,
        "Ground-pick policy (roller: the crouch)",
    ),
    entry("policy.kick_left", Kind::OptionalPath, "Left-kick policy"),
    entry("policy.kick_right", Kind::OptionalPath, "Right-kick policy"),
    entry("policy.roulade", Kind::OptionalPath, "Forward-roll policy"),
    entry(
        "policy.action_scale",
        Kind::OptionalFloat,
        "Policy output to joint offset; unset resolves per mode",
    ),
    entry(
        "policy.standing_action_scale",
        Kind::Float,
        "Action scale while standing",
    ),
    entry(
        "policy.standing_gain_ratio",
        Kind::Float,
        "Standing runs at this fraction of gain",
    ),
    entry(
        "policy.gain",
        Kind::Integer,
        "Servo position P gain while running",
    ),
    entry(
        "policy.head_lowpass",
        Kind::OptionalFloat,
        "Low-pass on head targets; must match training (0.5)",
    ),
    entry(
        "policy.legs_lowpass",
        Kind::OptionalFloat,
        "Low-pass on leg targets; walking default 0.7",
    ),
    entry(
        "policy.footstep_control",
        Kind::Bool,
        "Walk on planned footsteps (robotctl robot goto); on by default, its two networks come with updates (docs/robot/footsteps.md)",
    ),
    entry(
        "policy.footsteps",
        Kind::OptionalPath,
        "Footstep policy file; unset = pollen-robotics/microduck-footsteps-v2 in the library, kept current by updaterd",
    ),
    entry(
        "policy.footstep_planner",
        Kind::OptionalPath,
        "FootstepNet planner file; unset = pollen-robotics/microduck-footsteps-v2 in the library, kept current by updaterd",
    ),
    entry(
        "policy.footsteps_action_scale",
        Kind::OptionalFloat,
        "Footstep policy output scale; unset = 1.0 (trained to be applied whole)",
    ),
    entry(
        "policy.footsteps_legs_lowpass",
        Kind::OptionalFloat,
        "Low-pass on leg targets under the footstep policy; unset = none (trained unfiltered)",
    ),
    entry(
        "policy.footsteps_level_feet",
        Kind::Bool,
        "Choose a footstep walk's support foot against the floor, not the IMU's vertical",
    ),
    entry(
        "policy.ground_pick_period",
        Kind::OptionalFloat,
        "One ground-pick cycle, seconds; unset resolves per mode",
    ),
    entry(
        "policy.ground_pick_action_scale",
        Kind::OptionalFloat,
        "Action scale during the ground pick; unset resolves per mode",
    ),
    entry(
        "policy.ground_pick_gain_ratio",
        Kind::Float,
        "Gain multiplier during the ground pick",
    ),
    entry(
        "policy.accel_vx",
        Kind::OptionalFloat,
        "Forward/back acceleration limit, m/s²; unset: none walking, 1.0 roller; 0 none",
    ),
    entry(
        "policy.accel_vy",
        Kind::OptionalFloat,
        "Sideways acceleration limit, m/s²; unset or 0: none",
    ),
    entry(
        "policy.accel_vyaw",
        Kind::OptionalFloat,
        "Yaw acceleration limit, rad/s²; unset or 0: none",
    ),
    feature(
        "policy.voltage_adapt",
        Kind::Bool,
        "Scale actions with battery voltage (nominal/measured)",
    ),
    entry(
        "policy.nominal_voltage",
        Kind::Float,
        "Reference voltage the gains were identified at",
    ),
    feature(
        "policy.allow_community",
        Kind::Bool,
        "Allow fetching policies from outside pollen-robotics on the Hub",
    ),
    // ── [safety] ─────────────────────────────────────────────────────────────
    entry(
        "safety.fall_gravity_z",
        Kind::Float,
        "Projected-gravity z above which the robot counts as fallen",
    ),
    entry(
        "safety.fall_debounce_ms",
        Kind::Integer,
        "How long past the threshold before the fall verdict holds",
    ),
    entry(
        "safety.deadman_ms",
        Kind::Integer,
        "Intent age past which velocity is zeroed",
    ),
    entry(
        "safety.gain_limp",
        Kind::Integer,
        "The gain limp-fall yields at",
    ),
    feature(
        "safety.battery_empty_shutdown",
        Kind::Bool,
        "Sit and power off when the battery EMA reaches empty",
    ),
    feature(
        "safety.limp_fall",
        Kind::Bool,
        "Go limp while falling, land soft, pose back, hand to standing",
    ),
    entry(
        "safety.limp_fall_tilt_z",
        Kind::Float,
        "Tilt the robot must already be past before a prediction counts",
    ),
    entry(
        "safety.limp_fall_predict_z",
        Kind::Float,
        "Where the extrapolated tilt must reach to count as falling",
    ),
    entry(
        "safety.limp_fall_lookahead_ms",
        Kind::Integer,
        "How far ahead the tilt rate is extrapolated",
    ),
    entry(
        "safety.limp_fall_debounce_ms",
        Kind::Integer,
        "How long the fall verdict holds before the gains drop",
    ),
    entry(
        "safety.limp_fall_arm_ms",
        Kind::Integer,
        "How long the robot must stand before a fall can fire",
    ),
    entry(
        "safety.limp_fall_still_rate",
        Kind::Float,
        "Angular rate below which the robot counts as landed, rad/s",
    ),
    entry(
        "safety.limp_fall_still_ms",
        Kind::Integer,
        "How long it must stay that still before the limp ends",
    ),
    entry(
        "safety.limp_fall_max_ms",
        Kind::Integer,
        "Hard cap on the limp, however the landing reads",
    ),
    entry(
        "safety.limp_fall_pose_ms",
        Kind::Integer,
        "Ramp back to the standing pose, once landed",
    ),
    entry(
        "safety.limp_fall_pose_gain",
        Kind::Integer,
        "Gain for that ramp — softened standing, not limp",
    ),
    entry(
        "safety.limp_fall_standup_ms",
        Kind::Integer,
        "How long a stand-up may take before it is re-posed and retried",
    ),
    entry(
        "safety.limp_fall_standup_retries",
        Kind::Integer,
        "Stuck stand-ups retried in a row before parking at home; 0 is off",
    ),
    entry(
        "safety.limp_fall_standup_resume_ms",
        Kind::Integer,
        "How long a parked robot must stand still on its feet to resume",
    ),
    // ── [duck_detector] ──────────────────────────────────────────────────────
    feature(
        "duck_detector.enabled",
        Kind::Bool,
        "Look for other ducks all the time, for the console's overlay (mediad; needs a restart)",
    ),
    entry(
        "duck_detector.model",
        Kind::OptionalPath,
        "Model to run; unset = the installed set, .rknn on the NPU before .onnx on the CPU",
    ),
    entry(
        "duck_detector.hz",
        Kind::OptionalFloat,
        "Overlay looks per second; unset = 2, a thermal limit — flat out cooks the board",
    ),
    entry(
        "duck_detector.threshold",
        Kind::OptionalFloat,
        "Confidence a detection needs; unset = the model's own",
    ),
    // ── [person_detector] ──────────────────────────────────────────────────────
    feature(
        "person_detector.enabled",
        Kind::Bool,
        "Look for people all the time, for the console's overlay (mediad; needs a restart)",
    ),
    entry(
        "person_detector.model",
        Kind::OptionalPath,
        "Model to run; unset = the installed set, .rknn on the NPU before .onnx on the CPU",
    ),
    entry(
        "person_detector.hz",
        Kind::OptionalFloat,
        "Overlay looks per second; unset = 2, a thermal limit — flat out cooks the board",
    ),
    entry(
        "person_detector.threshold",
        Kind::OptionalFloat,
        "Confidence a detection needs; unset = the model's own",
    ),
    // ── [object_detector] ──────────────────────────────────────────────────────
    feature(
        "object_detector.enabled",
        Kind::Bool,
        "Look for small things on the floor all the time, for the console's overlay (mediad; needs a restart)",
    ),
    entry(
        "object_detector.model",
        Kind::OptionalPath,
        "Model to run; unset = the installed set, .rknn on the NPU before .onnx on the CPU",
    ),
    entry(
        "object_detector.hz",
        Kind::OptionalFloat,
        "Overlay looks per second; unset = 2, a thermal limit — flat out cooks the board",
    ),
    entry(
        "object_detector.threshold",
        Kind::OptionalFloat,
        "Confidence a detection needs; unset = the model's own",
    ),
    // ── [chorale] ────────────────────────────────────────────────────────────
    feature(
        "chorale.accept",
        Kind::Bool,
        "Sing with nearby ducks — off means silent AND invisible on the air",
    ),
    entry(
        "chorale.library",
        Kind::OptionalPath,
        "Where downloaded pieces are read; unset = /var/lib/robot/chorale, as updaterd writes them",
    ),
    // ── [idle] ───────────────────────────────────────────────────────────────
    feature(
        "idle.enabled",
        Kind::TriBool,
        "Look around while nothing is happening; unset: on walking, off on the roller",
    ),
    entry(
        "idle.after_s",
        Kind::Float,
        "Seconds still before it starts looking around",
    ),
    entry("idle.fade_s", Kind::Float, "Seconds to fade in, and out"),
    entry(
        "idle.glance_yaw",
        Kind::Float,
        "Furthest a glance turns left or right, radians",
    ),
    entry(
        "idle.glance_pitch",
        Kind::Float,
        "Furthest a glance tips up or down, radians",
    ),
    entry(
        "idle.glance_neck",
        Kind::Float,
        "Furthest a glance leans the neck forward or back, radians",
    ),
    entry(
        "idle.glance_mouth",
        Kind::Float,
        "How far a look opens the beak at most, 0..1",
    ),
    entry(
        "idle.tilt_roll",
        Kind::Float,
        "The curious sideways tilt, radians",
    ),
    entry(
        "idle.tilt_chance",
        Kind::Float,
        "How often a glance comes with the tilt, 0..1",
    ),
    entry(
        "idle.centre_chance",
        Kind::Float,
        "How often a glance goes back to the middle, 0..1",
    ),
    entry(
        "idle.glance_min",
        Kind::Float,
        "Least a new look moves from the last, radians",
    ),
    entry(
        "idle.hold_min_s",
        Kind::Float,
        "Shortest look before picking somewhere new, seconds",
    ),
    entry(
        "idle.hold_max_s",
        Kind::Float,
        "Longest look before picking somewhere new, seconds",
    ),
    entry(
        "idle.move_min_s",
        Kind::Float,
        "Seconds a move takes, plus move_s_per_rad per radian",
    ),
    entry(
        "idle.move_s_per_rad",
        Kind::Float,
        "Extra seconds a move takes per radian travelled",
    ),
    entry(
        "idle.nudge_yaw",
        Kind::Float,
        "Small gaze shifts while holding a look, yaw radians; 0 = none",
    ),
    entry(
        "idle.nudge_pitch",
        Kind::Float,
        "Small gaze shifts while holding a look, pitch radians; 0 = none",
    ),
    entry(
        "idle.nudge_every_min_s",
        Kind::Float,
        "Shortest gap between those shifts, seconds",
    ),
    entry(
        "idle.nudge_every_max_s",
        Kind::Float,
        "Longest gap between those shifts, seconds",
    ),
    entry(
        "idle.drift",
        Kind::Float,
        "Slow drift on every head axis, radians",
    ),
    entry(
        "idle.drift_hz",
        Kind::Float,
        "How fast the drift wanders, Hz",
    ),
    entry(
        "idle.breath_m",
        Kind::Float,
        "Breath, metres of body height (standing network only)",
    ),
    entry("idle.breath_period_s", Kind::Float, "Seconds per breath"),
    entry(
        "idle.doze_tau_s",
        Kind::Float,
        "Seconds until it has mostly calmed down",
    ),
    entry(
        "idle.doze_floor",
        Kind::Float,
        "How calm it gets, 0..1 — 1 never dozes",
    ),
    entry(
        "idle.yawn_after_s",
        Kind::Float,
        "Seconds idle before it may yawn",
    ),
    entry(
        "idle.yawn_every_s",
        Kind::Float,
        "About how often it yawns after that, seconds; 0 = never",
    ),
    entry("idle.yawn_s", Kind::Float, "How long a yawn lasts, seconds"),
    entry(
        "idle.yawn_open",
        Kind::Float,
        "How far a yawn opens the mouth, 0..1",
    ),
    entry(
        "idle.yawn_pitch",
        Kind::Float,
        "How far a yawn tips the head, radians; negative is up",
    ),
    // ── [pickup] ─────────────────────────────────────────────────────────────
    feature(
        "pickup.enabled",
        Kind::Bool,
        "Pause the policy while the robot is held, resume when put down",
    ),
    entry(
        "pickup.model",
        Kind::OptionalPath,
        "Pick-up classifier; unset = the release's copy",
    ),
    entry(
        "pickup.pause_threshold",
        Kind::Float,
        "Pause above this p(held), held for 100 ms",
    ),
    entry(
        "pickup.resume_threshold",
        Kind::Float,
        "Resume below this p(held), held for 80 ms — higher resumes sooner after a put-down",
    ),
    // ── [theremin] ───────────────────────────────────────────────────────────
    feature(
        "theremin.enabled",
        Kind::Bool,
        "The ToF theremin may be picked up at all — off by default (robot.theremin starts it)",
    ),
    entry("theremin.socket", Kind::Text, "tofd's depth stream"),
    entry(
        "theremin.near_m",
        Kind::Float,
        "Nearest playable range, metres",
    ),
    entry(
        "theremin.far_m",
        Kind::Float,
        "Farthest playable range, metres",
    ),
    entry(
        "theremin.min_zones",
        Kind::Integer,
        "Fewest zones that make a hand",
    ),
    entry(
        "theremin.statuses",
        Kind::IntegerList,
        "ToF status bytes believed — this list decides how far the instrument reaches",
    ),
    entry(
        "theremin.hold_ms",
        Kind::Integer,
        "How long a note rides over a sensor dropout, milliseconds",
    ),
    // ── [laser] ──────────────────────────────────────────────────────────────
    feature(
        "laser.enabled",
        Kind::Bool,
        "Laser tracking is on from boot — robotctl laser-track on|off switches it live",
    ),
    entry(
        "laser.socket",
        Kind::Text,
        "mediad's local socket (media.laser)",
    ),
    entry(
        "laser.core_y",
        Kind::Integer,
        "Luma a dot's white core must reach, 0-255",
    ),
    entry(
        "laser.core_min",
        Kind::Integer,
        "Fewest sampled pixels in a dot's core — fewer is a glint",
    ),
    entry(
        "laser.core_max",
        Kind::Integer,
        "Most sampled pixels in a dot's core — more is a lamp",
    ),
    entry(
        "laser.v_min",
        Kind::Integer,
        "Red chroma (V) a halo pixel must reach to count as red, 128 = grey",
    ),
    entry(
        "laser.u_max",
        Kind::Integer,
        "Blue chroma (U) a halo pixel must stay under to count as red, 128 = grey",
    ),
    entry(
        "laser.min_red",
        Kind::Float,
        "Share of the halo that must be red, 0-1 — read red= in robotctl laser-track",
    ),
    entry(
        "laser.min_contrast",
        Kind::Integer,
        "How much redder the halo must be than beyond it — raise if it chases red things",
    ),
    entry(
        "laser.search_hz",
        Kind::Float,
        "Looks per second with no dot in sight",
    ),
    entry(
        "laser.track_hz",
        Kind::Float,
        "Looks per second while following a dot",
    ),
    entry("laser.head", Kind::Bool, "Point the head at the dot"),
    entry("laser.walk", Kind::Bool, "Walk to the dot"),
    entry(
        "laser.memory_ms",
        Kind::Integer,
        "How long a dot out of sight is still followed, milliseconds",
    ),
    entry(
        "laser.stop_m",
        Kind::Float,
        "Stop walking this close to the dot, metres",
    ),
    entry(
        "laser.max_range_m",
        Kind::Float,
        "Ignore dots projected farther than this, metres",
    ),
    entry(
        "laser.k_dist",
        Kind::Float,
        "Forward speed per metre of distance left — higher is keener",
    ),
    entry(
        "laser.k_yaw",
        Kind::Float,
        "Turn rate per radian of bearing — higher turns harder, too high wobbles",
    ),
    entry("laser.vx_max", Kind::Float, "Fastest forward speed, m/s"),
    entry("laser.vyaw_max", Kind::Float, "Fastest turn, rad/s"),
    entry(
        "laser.floor_offset_m",
        Kind::Float,
        "Raise (+) or lower (-) the floor if reported distances are off, metres",
    ),
    // ── [soccer] ─────────────────────────────────────────────────────────────
    entry(
        "soccer.socket",
        Kind::Text,
        "mediad's local socket (media.ball)",
    ),
    entry(
        "soccer.u_min",
        Kind::Integer,
        "Blue chroma (U) a ball pixel must reach, 0-255, 128 = grey — read peak in robotctl soccer",
    ),
    entry(
        "soccer.v_min",
        Kind::Integer,
        "Red chroma (V) a ball pixel must reach, 0-255, 128 = grey",
    ),
    entry(
        "soccer.y_min",
        Kind::Integer,
        "Luma a ball pixel must reach, 0-255",
    ),
    entry(
        "soccer.min_cells",
        Kind::Integer,
        "Fewest 4x4-pixel cells that make a ball — raise if it chases specks",
    ),
    entry(
        "soccer.min_fill",
        Kind::Float,
        "How much of its box the blob must fill, 0-1 (a disc is 0.79)",
    ),
    entry(
        "soccer.max_aspect",
        Kind::Float,
        "Longest over shortest side of the blob, for a blob clear of the edge",
    ),
    entry(
        "soccer.search_hz",
        Kind::Float,
        "Looks per second with no ball in sight",
    ),
    entry(
        "soccer.track_hz",
        Kind::Float,
        "Looks per second while following the ball",
    ),
    entry("soccer.head", Kind::Bool, "Point the head at the ball"),
    entry(
        "soccer.walk",
        Kind::Bool,
        "Walk to the ball — off to tune the detector on a robot that stays put",
    ),
    entry("soccer.kick", Kind::Bool, "Kick once lined up"),
    entry(
        "soccer.ball_radius_m",
        Kind::Float,
        "The ball's radius, metres",
    ),
    entry(
        "soccer.memory_ms",
        Kind::Integer,
        "How long a ball out of sight is still walked to, milliseconds",
    ),
    entry(
        "soccer.close_memory_ms",
        Kind::Integer,
        "The same within approach_m, where the ball is under the beak, milliseconds",
    ),
    entry(
        "soccer.max_range_m",
        Kind::Float,
        "Ignore balls projected farther than this, metres",
    ),
    entry(
        "soccer.floor_offset_m",
        Kind::Float,
        "Raise (+) or lower (-) the floor if reported distances are off, metres",
    ),
    entry(
        "soccer.search_vyaw",
        Kind::Float,
        "Turn rate while no ball is known, rad/s, + is left; 0 stands still",
    ),
    entry(
        "soccer.approach_m",
        Kind::Float,
        "Nearer than this, line a foot up rather than walk at the ball, metres",
    ),
    entry(
        "soccer.align_rad",
        Kind::Float,
        "Turn in place until the ball is this close to straight ahead, then walk, radians",
    ),
    entry(
        "soccer.kick_x_m",
        Kind::Float,
        "Ball centre this far ahead of the trunk to kick, metres",
    ),
    entry(
        "soccer.kick_y_m",
        Kind::Float,
        "Ball centre this far to the side to kick, metres (+ for kick_left)",
    ),
    entry(
        "soccer.tol_x_m",
        Kind::Float,
        "How far off kick_x_m still kicks, metres",
    ),
    entry(
        "soccer.tol_y_m",
        Kind::Float,
        "How far off kick_y_m still kicks, metres",
    ),
    entry(
        "soccer.settle_ms",
        Kind::Integer,
        "How long the ball must sit in the kick spot first, milliseconds",
    ),
    entry(
        "soccer.stall_ms",
        Kind::Integer,
        "Near the spot this long without reaching it, kick from there, milliseconds",
    ),
    entry(
        "soccer.ready_ms",
        Kind::Integer,
        "Lined up, stand still with the head neutral this long before kicking, milliseconds",
    ),
    entry(
        "soccer.cooldown_ms",
        Kind::Integer,
        "After a kick, how long before looking again, milliseconds",
    ),
    entry("soccer.k_x", Kind::Float, "Forward speed per metre to go"),
    entry(
        "soccer.k_y",
        Kind::Float,
        "Sideways speed per metre to go while lining up",
    ),
    entry(
        "soccer.k_yaw",
        Kind::Float,
        "Turn rate per radian of bearing",
    ),
    entry("soccer.vx_max", Kind::Float, "Fastest forward speed, m/s"),
    entry(
        "soccer.vy_max",
        Kind::Float,
        "Fastest sideways speed while lining up, m/s",
    ),
    entry("soccer.vyaw_max", Kind::Float, "Fastest turn, rad/s"),
    // ── [follow] ─────────────────────────────────────────────────────────────
    feature(
        "follow.enabled",
        Kind::Bool,
        "Follow a duck or a person: head on it, walking after it (switches live)",
    ),
    entry(
        "follow.socket",
        Kind::Text,
        "mediad's local socket, where media.detect is served",
    ),
    entry(
        "follow.target",
        Kind::Choice(crate::FOLLOW_TARGET_LABELS),
        "What to follow: any, duck or person — locked on one until it is gone",
    ),
    entry("follow.head", Kind::Bool, "Point the head at it"),
    entry(
        "follow.walk",
        Kind::Bool,
        "Walk after it — off, only the head follows",
    ),
    entry(
        "follow.search_hz",
        Kind::Float,
        "Looks per second with nothing in sight",
    ),
    entry(
        "follow.track_hz",
        Kind::Float,
        "Looks per second while following",
    ),
    entry(
        "follow.memory_ms",
        Kind::Integer,
        "How long a target out of sight is still followed and kept, milliseconds",
    ),
    entry(
        "follow.gate_m",
        Kind::Float,
        "How far the target may move between looks and still be the same one, metres",
    ),
    entry(
        "follow.duck_stop_m",
        Kind::Float,
        "Distance kept from a duck, metres",
    ),
    entry(
        "follow.person_stop_m",
        Kind::Float,
        "Distance kept from a person, metres",
    ),
    entry(
        "follow.max_range_m",
        Kind::Float,
        "Ignore anything farther than this, metres",
    ),
    entry(
        "follow.duck_veto",
        Kind::Float,
        "A person box this much covered by a duck box is the duck, 0–1",
    ),
    entry(
        "follow.k_dist",
        Kind::Float,
        "Forward speed per metre of distance left, 1/s",
    ),
    entry(
        "follow.k_yaw",
        Kind::Float,
        "Turn rate per radian of bearing, 1/s",
    ),
    entry("follow.vx_max", Kind::Float, "Fastest forward speed, m/s"),
    entry("follow.vyaw_max", Kind::Float, "Fastest turn, rad/s"),
    entry(
        "follow.floor_offset_m",
        Kind::Float,
        "Raises the floor under the trunk, metres — for distances consistently off",
    ),
    // ── [object] ─────────────────────────────────────────────────────────────
    entry(
        "object.socket",
        Kind::Text,
        "mediad's local socket, where media.detect is served",
    ),
    entry(
        "object.search_hz",
        Kind::Float,
        "Looks per second with no object in sight",
    ),
    entry(
        "object.track_hz",
        Kind::Float,
        "Looks per second while an object is in sight",
    ),
    entry(
        "object.height_m",
        Kind::Float,
        "How tall the object is taken to be, metres — its box centre sits at half this",
    ),
    entry(
        "object.camera_yaw_deg",
        Kind::Float,
        "The camera looks this far left of the head model, degrees — from `robotctl robot object --truth`",
    ),
    entry(
        "object.camera_pitch_deg",
        Kind::Float,
        "The camera looks this far further down than the head model, degrees",
    ),
    entry(
        "object.latency_ms",
        Kind::Integer,
        "How old a frame is when the detector starts on it, milliseconds",
    ),
    entry(
        "object.angle_sigma_deg",
        Kind::Float,
        "What is not known about where the camera points, degrees — what the uncertainty is made of",
    ),
    entry(
        "object.gate_m",
        Kind::Float,
        "How far from the estimate a box may land and still be the same object, metres",
    ),
    entry(
        "object.memory_ms",
        Kind::Integer,
        "How long an object out of sight is remembered, milliseconds",
    ),
    entry(
        "object.close_memory_ms",
        Kind::Integer,
        "The same within close_m, where it goes under the beak, milliseconds",
    ),
    entry(
        "object.close_m",
        Kind::Float,
        "Within this of the trunk an object is remembered for close_memory_ms, metres",
    ),
    entry(
        "object.max_range_m",
        Kind::Float,
        "Ignore a box that lands farther than this, metres",
    ),
    entry(
        "object.floor_offset_m",
        Kind::Float,
        "Raises the floor under the trunk, metres — for positions consistently off",
    ),
    entry(
        "object.down_m",
        Kind::Float,
        "Head mode down: the floor point looked at, metres ahead of the trunk",
    ),
    entry(
        "object.search_m",
        Kind::Float,
        "Head mode track with nothing in sight: the floor point looked at, metres ahead",
    ),
    entry(
        "object.long_min",
        Kind::Float,
        "Length over width from which an object is a long one, with a direction",
    ),
    // ── [fetch] ──────────────────────────────────────────────────────────────
    entry(
        "fetch.skill",
        Kind::Text,
        "The grasp skill the fetch triggers — it must declare a command range",
    ),
    entry(
        "fetch.aim_x_m",
        Kind::Float,
        "Where the object should be when the grasp is triggered, metres ahead of the trunk",
    ),
    entry(
        "fetch.aim_y_m",
        Kind::Float,
        "And metres to the left of it (negative is right)",
    ),
    entry(
        "fetch.accept_x_m",
        Kind::Float,
        "How far from the aim along x the grasp is still triggered, metres",
    ),
    entry(
        "fetch.accept_y_m",
        Kind::Float,
        "How far from the aim along y the grasp is still triggered, metres",
    ),
    entry(
        "fetch.max_tries",
        Kind::Integer,
        "How many times a fetch tries before giving up",
    ),
    entry(
        "fetch.max_corrections",
        Kind::Integer,
        "Corrective walks one try may take when the last look is outside the box",
    ),
    entry(
        "fetch.leg_m",
        Kind::Float,
        "The longest single footstep goal of the approach, metres (at most 1)",
    ),
    entry(
        "fetch.find_timeout_ms",
        Kind::Integer,
        "How long it looks for an object before giving up, milliseconds",
    ),
    entry(
        "fetch.turn_deg",
        Kind::Float,
        "How far it turns in place when the head sweep found nothing, degrees — 0 never turns",
    ),
    entry(
        "fetch.settle_ms",
        Kind::Integer,
        "How long it stands after a walk before believing a look, milliseconds",
    ),
    entry(
        "fetch.look_ms",
        Kind::Integer,
        "How long the last look waits for fresh sightings, milliseconds",
    ),
    entry(
        "fetch.looks_min",
        Kind::Integer,
        "How many fresh sightings the last look needs",
    ),
    entry(
        "fetch.sigma_max_m",
        Kind::Float,
        "The estimate's uncertainty above which no grasp is triggered, metres",
    ),
    entry(
        "fetch.remembered_max_ms",
        Kind::Integer,
        "Unseen at the last look, the remembered place is used if seen less than this ago, milliseconds",
    ),
    entry(
        "fetch.reaim_m",
        Kind::Float,
        "While walking, re-aim when the estimate has moved the goal by more than this, metres",
    ),
    entry(
        "fetch.ready_ms",
        Kind::Integer,
        "How long the head is given to reach a pose the grasp starts from, milliseconds",
    ),
    entry(
        "fetch.grasp_timeout_ms",
        Kind::Integer,
        "The longest a grasp may take, milliseconds",
    ),
    entry(
        "fetch.check_ms",
        Kind::Integer,
        "After the grasp, how long the beak and the floor are watched, milliseconds",
    ),
    entry(
        "fetch.held_mouth_deg",
        Kind::Float,
        "Beak opening at or above which it holds something, degrees — check it on the robot",
    ),
    entry(
        "fetch.retry_back_m",
        Kind::Float,
        "After a grasp that missed, the step back before the next try, metres (0 for none)",
    ),
    entry(
        "fetch.handover_m",
        Kind::Float,
        "Distance from the standing place where the walking policy hands over to footsteps, metres (0: footsteps all the way)",
    ),
    entry(
        "fetch.lookahead_steps",
        Kind::Integer,
        "Planned footsteps the approach's twist looks ahead",
    ),
    entry(
        "fetch.step_period_s",
        Kind::Float,
        "Duration of one planned step, seconds, that turns the plan into a speed",
    ),
    entry(
        "fetch.drive_vx_max",
        Kind::Float,
        "Fastest the approach walks forward or back, m/s (trained to 0.4)",
    ),
    entry(
        "fetch.drive_vy_max",
        Kind::Float,
        "Fastest the approach walks sideways, m/s (trained to 0.3)",
    ),
    entry(
        "fetch.drive_wz_max",
        Kind::Float,
        "Fastest the approach turns, rad/s (trained to 1.0)",
    ),
    entry(
        "fetch.drive_accel",
        Kind::Float,
        "How fast the approach's twist may change, m/s² (four times that in rad/s² for the turn)",
    ),
    entry(
        "fetch.turn_first_deg",
        Kind::Float,
        "Object this far off the heading, degrees: turn on the spot to face it before walking",
    ),
    entry(
        "fetch.across",
        Kind::Bool,
        "Stand so that a long object lies across the beak, from its nearer side",
    ),
    entry(
        "fetch.across_max_deg",
        Kind::Float,
        "A long object lying farther than this from across the beak is corrected before the grasp",
    ),
    entry(
        "fetch.clear_m",
        Kind::Float,
        "How far the soles stay from the object's footprint, metres",
    ),
    entry(
        "fetch.timeout_ms",
        Kind::Integer,
        "The longest a whole fetch may take, milliseconds",
    ),
    // ── [dock] ───────────────────────────────────────────────────────────────
    entry(
        "dock.tag_id",
        Kind::Integer,
        "Number of the tag on the dock, in the AprilTag 36h11 family",
    ),
    entry(
        "dock.tag_size_m",
        Kind::Float,
        "Side of the dock tag's black square, metres: measure the print",
    ),
    entry(
        "dock.tag_ahead_m",
        Kind::Float,
        "The dock tag's middle, metres ahead of a docked robot's trunk",
    ),
    entry(
        "dock.near_tag_id",
        Kind::Integer,
        "Number of the small tag behind it, between the robot's feet",
    ),
    entry(
        "dock.near_tag_size_m",
        Kind::Float,
        "Side of the small tag's black square, metres; 0 for none",
    ),
    entry(
        "dock.near_tag_ahead_m",
        Kind::Float,
        "The small tag's middle, metres ahead of a docked robot's trunk",
    ),
    entry(
        "dock.deck_m",
        Kind::Float,
        "Height of the dock's deck above the floor, metres",
    ),
    entry(
        "dock.stage_m",
        Kind::Float,
        "Where the robot stands to measure the dock, metres ahead of the docked trunk",
    ),
    entry(
        "dock.turn_m",
        Kind::Float,
        "Where the robot stands turned round, before backing up, metres ahead of the docked trunk",
    ),
    entry(
        "dock.stand_m",
        Kind::Float,
        "Where the feet go before sitting, metres ahead of the docked trunk",
    ),
    entry(
        "dock.stand_left_m",
        Kind::Float,
        "And how far to the left of its middle line, metres: the sitting down leans to one side",
    ),
    entry(
        "dock.land_m",
        Kind::Float,
        "Where backing up stops to look at the tags, metres ahead of the docked trunk",
    ),
    entry(
        "dock.accept_x_m",
        Kind::Float,
        "How far along the dock the feet may be off and the robot still sit, metres",
    ),
    entry(
        "dock.accept_y_m",
        Kind::Float,
        "How far across the dock the feet may be off and the robot still sit, metres",
    ),
    entry(
        "dock.accept_yaw_deg",
        Kind::Float,
        "How far off the heading may be and the robot still sit, degrees",
    ),
    entry(
        "dock.seat_x_m",
        Kind::Float,
        "How far along the dock the trunk may be off after sitting, metres",
    ),
    entry(
        "dock.seat_y_m",
        Kind::Float,
        "How far across the dock the trunk may be off after sitting, metres",
    ),
    entry(
        "dock.back_speed",
        Kind::Float,
        "Backing speed on the walking gait, m/s; 0 backs up on footsteps",
    ),
    entry(
        "dock.max_corrections",
        Kind::Integer,
        "Corrections of the stance on the deck, per try",
    ),
    entry(
        "dock.max_tries",
        Kind::Integer,
        "How many times a docking tries before giving up",
    ),
    entry(
        "dock.turn_deg",
        Kind::Float,
        "Turn in place when no dock is in sight, degrees",
    ),
    entry(
        "dock.find_timeout_ms",
        Kind::Integer,
        "How long to look for the dock before giving up, ms",
    ),
    entry(
        "dock.settle_ms",
        Kind::Integer,
        "How long to stand after a walk before believing a look, ms",
    ),
    entry(
        "dock.look_ms",
        Kind::Integer,
        "How long one measurement of the dock waits for its looks, ms",
    ),
    entry(
        "dock.looks_min",
        Kind::Integer,
        "Looks one measurement of the dock takes",
    ),
    entry(
        "dock.sit_ms",
        Kind::Integer,
        "How long sitting down is given, ms",
    ),
    entry(
        "dock.timeout_ms",
        Kind::Integer,
        "The longest a whole docking may take, ms",
    ),
    // ── [head_imu] ───────────────────────────────────────────────────────────
    feature(
        "head_imu.enabled",
        Kind::Bool,
        "Read the head IMU at all — default off on zero3 (BMI088, ~4% of a core), on on beta (LSM6DSV16X, fused on the chip)",
    ),
    // ── [map] ────────────────────────────────────────────────────────────────
    feature(
        "map.enabled",
        Kind::Bool,
        "Build the onboard map from the ToF and the legs (mapd); it maps where the robot stops",
    ),
    entry("map.path", Kind::Text, "Where the map is kept"),
    entry(
        "map.autosave_s",
        Kind::Integer,
        "Seconds between saves while the map changes — what a power cut can lose",
    ),
    entry(
        "map.state_hz",
        Kind::Integer,
        "How often mapd reads the robot state, Hz",
    ),
    entry(
        "map.tof_latency_ms",
        Kind::Float,
        "How long before its stamp a depth frame was captured, ms — wrong smears walls",
    ),
    // ── [audio] ──────────────────────────────────────────────────────────────
    feature(
        "audio.enabled",
        Kind::Bool,
        "The voice and the microphone; off walks identically and stays quiet",
    ),
    entry("audio.device", Kind::Text, "ALSA playback device"),
    entry("audio.bank", Kind::Text, "Voice bank directory"),
    feature(
        "audio.greet",
        Kind::Bool,
        "Quack once at startup — the audible \"robotd is running\"",
    ),
    feature(
        "audio.pet_detect",
        Kind::TriBool,
        "Coo when petted; unset means off — an opt-in",
    ),
    entry(
        "audio.pet_model",
        Kind::OptionalPath,
        "Petting classifier; unset = the release's copy",
    ),
    entry(
        "audio.pet_enter_threshold",
        Kind::Float,
        "Petting starts above this probability",
    ),
    entry(
        "audio.pet_exit_threshold",
        Kind::Float,
        "…and ends below this one (hysteresis)",
    ),
    entry(
        "audio.volume",
        Kind::Integer,
        "Speaker level, 0–100 % (0 mutes) — ←→ on the slider at the top of this editor",
    ),
    // ── [emotions] ───────────────────────────────────────────────────────────
    entry(
        "emotions.dir",
        Kind::Text,
        "Your own emotions, on top of the shipped set: <name>.json + <name>.wav",
    ),
    // ── [media] ──────────────────────────────────────────────────────────────
    feature(
        "media.source",
        Kind::Choice(crate::MEDIA_SOURCE_LABELS),
        "Where video comes from: the head camera, or a cheap test pattern for a board without one",
    ),
    feature(
        "media.quality",
        Kind::Choice(crate::QUALITY_LABELS),
        "Video frame size and rate; 720p30 is the rung mediad was measured at",
    ),
    entry(
        "media.bitrate",
        Kind::OptionalInteger,
        "Starting video bitrate, bits/s — unset follows the quality",
    ),
    entry(
        "media.intrinsics",
        Kind::Record(
            "width = 1280\nheight = 720\nfx = 1809.5\nfy = 1809.5\ncx = 640.0\ncy = 360.0",
        ),
        "This robot's own camera calibration — a per-robot solve writes it; absent, mediad publishes the family's",
    ),
    entry(
        "media.congestion_control",
        Kind::Choice(crate::CONGESTION_LABELS),
        "Adapt the send rate to the link — disabled costs adaptivity and saves a core's worth",
    ),
    entry(
        "media.sensor",
        Kind::Choice(crate::MEDIA_SENSOR_LABELS),
        "Head camera sensor — board follows the declared board; naming one forces it",
    ),
    // ── [pad] ────────────────────────────────────────────────────────────────
    //
    // Which button runs which skill. Read by `padd`, not by `robotd` — but it lives in the same
    // file so `robotctl configure` stays the one editor a person has to know, and so a robot's
    // whole configuration is one thing to back up and one thing to diff.
    feature(
        "pad.a",
        Kind::Text,
        "Skill on the A button — `robotctl policy list` names what this robot has",
    ),
    feature("pad.b", Kind::Text, "Skill on the B button"),
    feature(
        "pad.x",
        Kind::Text,
        "Skill on the X button — re-sent while held",
    ),
    feature("pad.y", Kind::Text, "Skill on the Y button"),
    feature("pad.lb", Kind::Text, "Skill on the left bumper"),
    feature("pad.rb", Kind::Text, "Skill on the right bumper"),
    // ── [pad_imu_head_control] ───────────────────────────────────────────────
    //
    // Controller-IMU head control. Read by `padd`, like `[pad]`. Not `[head_imu]`, which is
    // the IMU in the robot's head.
    feature(
        "pad_imu_head_control.enabled",
        Kind::Bool,
        "In head + move mode (D-pad right), the pad's own IMU (Pro Controller) poses the head while the sticks drive; D-pad right again re-centres",
    ),
    entry(
        "pad_imu_head_control.gain",
        Kind::Float,
        "Head radians per pad radian — 1 follows the pad exactly, more amplifies the wrist",
    ),
    // ── [pad_drive] ──────────────────────────────────────────────────────────
    //
    // What full stick deflection asks for while walking. Read by `padd`, like `[pad]`. Signed
    // bounds in the robot's frame: a `_min` is negative.
    entry("pad_drive.vx_max", Kind::Float, "Full stick forward, m/s"),
    entry(
        "pad_drive.vx_min",
        Kind::Float,
        "Full stick back, m/s — negative (-0.2 is 0.2 m/s backward)",
    ),
    entry(
        "pad_drive.vy_max",
        Kind::Float,
        "Full stick left (strafe), m/s",
    ),
    entry(
        "pad_drive.vy_min",
        Kind::Float,
        "Full stick right (strafe), m/s — negative",
    ),
    entry("pad_drive.vyaw_max", Kind::Float, "Full turn left, rad/s"),
    entry(
        "pad_drive.vyaw_min",
        Kind::Float,
        "Full turn right, rad/s — negative",
    ),
    // ── [pad_axes], [pad_head], [pad_body], [pad_roller] ───────────────────────
    //
    // Which stick drives which command, and how far. Live in padd and netpadd, like [pad].
    entry(
        "pad_axes.deadzone",
        Kind::Float,
        "Stick deflection below this counts as centre, 0–1",
    ),
    entry(
        "pad_axes.drive.vx.source",
        Kind::Choice(crate::pad_axes::AXIS_SOURCES),
        "Drive (D-pad left): stick axis for forward speed, or none",
    ),
    entry(
        "pad_axes.drive.vx.invert",
        Kind::Bool,
        "Drive (D-pad left): reverse the forward speed stick",
    ),
    entry(
        "pad_axes.drive.vx.gain",
        Kind::Float,
        "Drive (D-pad left): forward speed sensitivity, ≥ 0 — above 1 reaches the limit early",
    ),
    entry(
        "pad_axes.drive.vy.source",
        Kind::Choice(crate::pad_axes::AXIS_SOURCES),
        "Drive (D-pad left): stick axis for strafe, or none",
    ),
    entry(
        "pad_axes.drive.vy.invert",
        Kind::Bool,
        "Drive (D-pad left): reverse the strafe stick",
    ),
    entry(
        "pad_axes.drive.vy.gain",
        Kind::Float,
        "Drive (D-pad left): strafe sensitivity, ≥ 0 — above 1 reaches the limit early",
    ),
    entry(
        "pad_axes.drive.vyaw.source",
        Kind::Choice(crate::pad_axes::AXIS_SOURCES),
        "Drive (D-pad left): stick axis for turn, or none",
    ),
    entry(
        "pad_axes.drive.vyaw.invert",
        Kind::Bool,
        "Drive (D-pad left): reverse the turn stick",
    ),
    entry(
        "pad_axes.drive.vyaw.gain",
        Kind::Float,
        "Drive (D-pad left): turn sensitivity, ≥ 0 — above 1 reaches the limit early",
    ),
    entry(
        "pad_axes.head.neck_pitch.source",
        Kind::Choice(crate::pad_axes::AXIS_SOURCES),
        "Head (D-pad up): stick axis for neck pitch, or none",
    ),
    entry(
        "pad_axes.head.neck_pitch.invert",
        Kind::Bool,
        "Head (D-pad up): reverse the neck pitch stick",
    ),
    entry(
        "pad_axes.head.neck_pitch.gain",
        Kind::Float,
        "Head (D-pad up): neck pitch sensitivity, ≥ 0 — above 1 reaches the limit early",
    ),
    entry(
        "pad_axes.head.head_pitch.source",
        Kind::Choice(crate::pad_axes::AXIS_SOURCES),
        "Head (D-pad up): stick axis for head pitch, or none",
    ),
    entry(
        "pad_axes.head.head_pitch.invert",
        Kind::Bool,
        "Head (D-pad up): reverse the head pitch stick",
    ),
    entry(
        "pad_axes.head.head_pitch.gain",
        Kind::Float,
        "Head (D-pad up): head pitch sensitivity, ≥ 0 — above 1 reaches the limit early",
    ),
    entry(
        "pad_axes.head.head_yaw.source",
        Kind::Choice(crate::pad_axes::AXIS_SOURCES),
        "Head (D-pad up): stick axis for head yaw, or none",
    ),
    entry(
        "pad_axes.head.head_yaw.invert",
        Kind::Bool,
        "Head (D-pad up): reverse the head yaw stick",
    ),
    entry(
        "pad_axes.head.head_yaw.gain",
        Kind::Float,
        "Head (D-pad up): head yaw sensitivity, ≥ 0 — above 1 reaches the limit early",
    ),
    entry(
        "pad_axes.head.head_roll.source",
        Kind::Choice(crate::pad_axes::AXIS_SOURCES),
        "Head (D-pad up): stick axis for head roll, or none",
    ),
    entry(
        "pad_axes.head.head_roll.invert",
        Kind::Bool,
        "Head (D-pad up): reverse the head roll stick",
    ),
    entry(
        "pad_axes.head.head_roll.gain",
        Kind::Float,
        "Head (D-pad up): head roll sensitivity, ≥ 0 — above 1 reaches the limit early",
    ),
    entry(
        "pad_axes.head_drive.vx.source",
        Kind::Choice(crate::pad_axes::AXIS_SOURCES),
        "Head + move (D-pad right): stick axis for forward speed, or none",
    ),
    entry(
        "pad_axes.head_drive.vx.invert",
        Kind::Bool,
        "Head + move (D-pad right): reverse the forward speed stick",
    ),
    entry(
        "pad_axes.head_drive.vx.gain",
        Kind::Float,
        "Head + move (D-pad right): forward speed sensitivity, ≥ 0 — above 1 reaches the limit early",
    ),
    entry(
        "pad_axes.head_drive.vy.source",
        Kind::Choice(crate::pad_axes::AXIS_SOURCES),
        "Head + move (D-pad right): stick axis for strafe, or none",
    ),
    entry(
        "pad_axes.head_drive.vy.invert",
        Kind::Bool,
        "Head + move (D-pad right): reverse the strafe stick",
    ),
    entry(
        "pad_axes.head_drive.vy.gain",
        Kind::Float,
        "Head + move (D-pad right): strafe sensitivity, ≥ 0 — above 1 reaches the limit early",
    ),
    entry(
        "pad_axes.head_drive.vyaw.source",
        Kind::Choice(crate::pad_axes::AXIS_SOURCES),
        "Head + move (D-pad right): stick axis for turn, or none",
    ),
    entry(
        "pad_axes.head_drive.vyaw.invert",
        Kind::Bool,
        "Head + move (D-pad right): reverse the turn stick",
    ),
    entry(
        "pad_axes.head_drive.vyaw.gain",
        Kind::Float,
        "Head + move (D-pad right): turn sensitivity, ≥ 0 — above 1 reaches the limit early",
    ),
    entry(
        "pad_axes.head_drive.neck_pitch.source",
        Kind::Choice(crate::pad_axes::AXIS_SOURCES),
        "Head + move (D-pad right): stick axis for neck pitch, or none",
    ),
    entry(
        "pad_axes.head_drive.neck_pitch.invert",
        Kind::Bool,
        "Head + move (D-pad right): reverse the neck pitch stick",
    ),
    entry(
        "pad_axes.head_drive.neck_pitch.gain",
        Kind::Float,
        "Head + move (D-pad right): neck pitch sensitivity, ≥ 0 — above 1 reaches the limit early",
    ),
    entry(
        "pad_axes.head_drive.head_pitch.source",
        Kind::Choice(crate::pad_axes::AXIS_SOURCES),
        "Head + move (D-pad right): stick axis for head pitch, or none",
    ),
    entry(
        "pad_axes.head_drive.head_pitch.invert",
        Kind::Bool,
        "Head + move (D-pad right): reverse the head pitch stick",
    ),
    entry(
        "pad_axes.head_drive.head_pitch.gain",
        Kind::Float,
        "Head + move (D-pad right): head pitch sensitivity, ≥ 0 — above 1 reaches the limit early",
    ),
    entry(
        "pad_axes.head_drive.head_yaw.source",
        Kind::Choice(crate::pad_axes::AXIS_SOURCES),
        "Head + move (D-pad right): stick axis for head yaw, or none",
    ),
    entry(
        "pad_axes.head_drive.head_yaw.invert",
        Kind::Bool,
        "Head + move (D-pad right): reverse the head yaw stick",
    ),
    entry(
        "pad_axes.head_drive.head_yaw.gain",
        Kind::Float,
        "Head + move (D-pad right): head yaw sensitivity, ≥ 0 — above 1 reaches the limit early",
    ),
    entry(
        "pad_axes.head_drive.head_roll.source",
        Kind::Choice(crate::pad_axes::AXIS_SOURCES),
        "Head + move (D-pad right): stick axis for head roll, or none",
    ),
    entry(
        "pad_axes.head_drive.head_roll.invert",
        Kind::Bool,
        "Head + move (D-pad right): reverse the head roll stick",
    ),
    entry(
        "pad_axes.head_drive.head_roll.gain",
        Kind::Float,
        "Head + move (D-pad right): head roll sensitivity, ≥ 0 — above 1 reaches the limit early",
    ),
    entry(
        "pad_axes.body_pose.z.source",
        Kind::Choice(crate::pad_axes::AXIS_SOURCES),
        "Body + head (D-pad down): stick axis for body height, or none",
    ),
    entry(
        "pad_axes.body_pose.z.invert",
        Kind::Bool,
        "Body + head (D-pad down): reverse the body height stick",
    ),
    entry(
        "pad_axes.body_pose.z.gain",
        Kind::Float,
        "Body + head (D-pad down): body height sensitivity, ≥ 0 — above 1 reaches the limit early",
    ),
    entry(
        "pad_axes.body_pose.pitch.source",
        Kind::Choice(crate::pad_axes::AXIS_SOURCES),
        "Body + head (D-pad down): stick axis for body pitch, or none",
    ),
    entry(
        "pad_axes.body_pose.pitch.invert",
        Kind::Bool,
        "Body + head (D-pad down): reverse the body pitch stick",
    ),
    entry(
        "pad_axes.body_pose.pitch.gain",
        Kind::Float,
        "Body + head (D-pad down): body pitch sensitivity, ≥ 0 — above 1 reaches the limit early",
    ),
    entry(
        "pad_axes.body_pose.roll.source",
        Kind::Choice(crate::pad_axes::AXIS_SOURCES),
        "Body + head (D-pad down): stick axis for body roll, or none",
    ),
    entry(
        "pad_axes.body_pose.roll.invert",
        Kind::Bool,
        "Body + head (D-pad down): reverse the body roll stick",
    ),
    entry(
        "pad_axes.body_pose.roll.gain",
        Kind::Float,
        "Body + head (D-pad down): body roll sensitivity, ≥ 0 — above 1 reaches the limit early",
    ),
    entry(
        "pad_axes.body_pose.neck_pitch.source",
        Kind::Choice(crate::pad_axes::AXIS_SOURCES),
        "Body + head (D-pad down): stick axis for neck pitch, or none",
    ),
    entry(
        "pad_axes.body_pose.neck_pitch.invert",
        Kind::Bool,
        "Body + head (D-pad down): reverse the neck pitch stick",
    ),
    entry(
        "pad_axes.body_pose.neck_pitch.gain",
        Kind::Float,
        "Body + head (D-pad down): neck pitch sensitivity, ≥ 0 — above 1 reaches the limit early",
    ),
    entry(
        "pad_axes.body_pose.head_pitch.source",
        Kind::Choice(crate::pad_axes::AXIS_SOURCES),
        "Body + head (D-pad down): stick axis for head pitch, or none",
    ),
    entry(
        "pad_axes.body_pose.head_pitch.invert",
        Kind::Bool,
        "Body + head (D-pad down): reverse the head pitch stick",
    ),
    entry(
        "pad_axes.body_pose.head_pitch.gain",
        Kind::Float,
        "Body + head (D-pad down): head pitch sensitivity, ≥ 0 — above 1 reaches the limit early",
    ),
    entry(
        "pad_axes.body_pose.head_yaw.source",
        Kind::Choice(crate::pad_axes::AXIS_SOURCES),
        "Body + head (D-pad down): stick axis for head yaw, or none",
    ),
    entry(
        "pad_axes.body_pose.head_yaw.invert",
        Kind::Bool,
        "Body + head (D-pad down): reverse the head yaw stick",
    ),
    entry(
        "pad_axes.body_pose.head_yaw.gain",
        Kind::Float,
        "Body + head (D-pad down): head yaw sensitivity, ≥ 0 — above 1 reaches the limit early",
    ),
    entry(
        "pad_axes.body_pose.head_roll.source",
        Kind::Choice(crate::pad_axes::AXIS_SOURCES),
        "Body + head (D-pad down): stick axis for head roll, or none",
    ),
    entry(
        "pad_axes.body_pose.head_roll.invert",
        Kind::Bool,
        "Body + head (D-pad down): reverse the head roll stick",
    ),
    entry(
        "pad_axes.body_pose.head_roll.gain",
        Kind::Float,
        "Body + head (D-pad down): head roll sensitivity, ≥ 0 — above 1 reaches the limit early",
    ),
    entry(
        "pad_head.neck_pitch_max",
        Kind::Float,
        "Full-deflection neck pitch, radians",
    ),
    entry(
        "pad_head.head_pitch_max",
        Kind::Float,
        "Full-deflection head pitch, radians",
    ),
    entry(
        "pad_head.head_yaw_max",
        Kind::Float,
        "Full-deflection head yaw, radians",
    ),
    entry(
        "pad_head.head_roll_max",
        Kind::Float,
        "Full-deflection head roll, radians",
    ),
    entry(
        "pad_head.expo",
        Kind::Float,
        "Head stick response curve, 0–1 — higher is finer near the centre, full stick unchanged",
    ),
    entry(
        "pad_head.max_speed",
        Kind::Float,
        "Fastest the sticks move the head target, rad/s; 0 is no cap",
    ),
    entry(
        "pad_body.z_min",
        Kind::Float,
        "Full crouch, metres — negative",
    ),
    entry("pad_body.z_max", Kind::Float, "Full rise, metres"),
    entry(
        "pad_body.pitch_max",
        Kind::Float,
        "Full-deflection body pitch, radians",
    ),
    entry(
        "pad_body.roll_max",
        Kind::Float,
        "Full-deflection body roll, radians",
    ),
    entry(
        "pad_roller.vx_max",
        Kind::Float,
        "On wheels: full push, m/s",
    ),
    entry(
        "pad_roller.vx_min",
        Kind::Float,
        "On wheels: full brake, m/s — negative",
    ),
    entry(
        "pad_roller.vy_max",
        Kind::Float,
        "On wheels: full strafe left, m/s",
    ),
    entry(
        "pad_roller.vy_min",
        Kind::Float,
        "On wheels: full strafe right, m/s — negative",
    ),
    entry(
        "pad_roller.vyaw_max",
        Kind::Float,
        "On wheels: full turn left, rad/s",
    ),
    entry(
        "pad_roller.vyaw_min",
        Kind::Float,
        "On wheels: full turn right, rad/s — negative",
    ),
    // ── [netpad] ─────────────────────────────────────────────────────────────
    //
    // The pad over UDP. `enabled` picks between `padd` and `netpadd`; restart both after.
    entry(
        "netpad.enabled",
        Kind::Bool,
        "Drive from UDP (netpadd) instead of the Bluetooth pad (padd) — restart both after",
    ),
    entry("netpad.port", Kind::Integer, "UDP port netpadd listens on"),
    entry(
        "netpad.max_hz",
        Kind::Integer,
        "Most intent frames a second sent to robotd, 10–100",
    ),
    entry(
        "netpad.stale_ms",
        Kind::Integer,
        "Nothing new from the UDP client for this long stops the robot — below safety.deadman_ms",
    ),
    entry(
        "netpad.timeout_ms",
        Kind::Integer,
        "Silence after which the UDP client counts as gone — at least stale_ms",
    ),
    // ── [autonomous] ─────────────────────────────────────────────────────────
    //
    // Read by `autod`, and by `padd`, which stays silent until the pad is touched while it is on.
    feature(
        "autonomous.enabled",
        Kind::Bool,
        "The duck on its own at boot: stands up with no pad, wanders, plays; touching the pad takes over — `robotctl autonomous on` switches it now",
    ),
    entry(
        "autonomous.pad_idle_s",
        Kind::Float,
        "Seconds of an untouched pad before the duck takes back over",
    ),
];

/// Sections that changed name: `(old, new)`.
///
/// The loader takes the old name through a `#[serde(alias)]` on the field, so a file written
/// before the rename keeps loading; the editor (`edit.rs`) carries the section to its new name so
/// its next save cannot leave both in one file, which the loader refuses as a duplicate. Listed
/// here, beside the registry, because the coverage test below has to know an alias is not a
/// section of its own — serde names aliases in its "unknown field" message like any other field.
pub const RENAMED_SECTIONS: &[(&str, &str)] = &[
    // The pad's IMU steering the head, a letter-swap away from `head_imu` — the IMU *in* the
    // head. Renamed 2026-09 for that reason alone.
    ("imu_head", "pad_imu_head_control"),
    // "detect" read as "detect what?" in the editor. Renamed 2026-09 for the thing it detects.
    ("detect", "duck_detector"),
];

/// The registry entry for a key, if it is one.
pub fn entry_for(key: &str) -> Option<&'static Entry> {
    REGISTRY.iter().find(|entry| entry.key == key)
}

/// Does this build have a `[section]` at all?
///
/// Separate from [`entry_for`] because an unknown *section* and an unknown *key inside a known
/// section* deserve different reports: one is a feature this build does not have, the other is
/// almost always a typo of a key next to it. `Params::load` says so in those terms.
pub fn has_section(section: &str) -> bool {
    REGISTRY
        .iter()
        .any(|entry| entry.key.split_once('.').is_some_and(|(s, _)| s == section))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Params;

    /// Every field a section actually has, `Option`s included — extracted from serde's own
    /// unknown-field error, which lists the expected fields by name.
    ///
    /// The trick exists because the honest alternatives cannot see everything: serializing
    /// `Params::default()` omits every `Option` at `None`, so a walk over it would let a new
    /// optional field slip past the completeness test silently. `deny_unknown_fields` is
    /// already on every section, so the rejection message is guaranteed to exist — this just
    /// reads the list serde was going to print anyway.
    fn fields_of(section: &str) -> Vec<String> {
        let probe = format!("[{section}]\n__no_such_key__ = 0\n");
        let error = toml::from_str::<Params>(&probe)
            .expect_err("deny_unknown_fields must reject the probe")
            .to_string();
        let fields: Vec<String> = error
            .split('`')
            .skip(1)
            .step_by(2)
            .filter(|name| *name != "__no_such_key__")
            .map(str::to_owned)
            .collect();
        assert!(
            !fields.is_empty(),
            "serde's error format changed and the coverage test is blind: {error}"
        );
        fields
    }

    fn collect_missing(key: &str, registry: &[&str], missing: &mut Vec<String>) {
        if registry.contains(&key) {
            return;
        }
        if registry
            .iter()
            .any(|entry| entry.starts_with(&format!("{key}.")))
        {
            for field in fields_of(key) {
                collect_missing(&format!("{key}.{field}"), registry, missing);
            }
        } else {
            missing.push(key.to_owned());
        }
    }

    /// The drift-proofing this module exists for: the registry names every key `Params`
    /// has — `Option` fields included — and nothing else. Add a field or a section and this
    /// test lists exactly the keys the registry (and so `robotctl configure`) does not know.
    #[test]
    fn the_registry_covers_every_key_exactly() {
        // Sections first, from the top level's own rejection message.
        let top = toml::from_str::<Params>("__no_such_section__ = 0\n")
            .expect_err("unknown sections are rejected")
            .to_string();
        let sections: Vec<String> = top
            .split('`')
            .skip(1)
            .step_by(2)
            .filter(|name| *name != "__no_such_section__")
            // An old name is an alias for a section already in this list, not a section.
            .filter(|name| !RENAMED_SECTIONS.iter().any(|(old, _)| old == name))
            .map(str::to_owned)
            .collect();
        // A sanity anchor so a serde message change cannot pass vacuously: the sections this
        // build certainly has must all be found.
        for known in [
            "bus",
            "control",
            "update_gate",
            "policy",
            "safety",
            "audio",
            "media",
        ] {
            assert!(sections.contains(&known.to_owned()), "{top}");
        }

        let registry: Vec<&str> = REGISTRY.iter().map(|entry| entry.key).collect();
        let mut missing: Vec<String> = Vec::new();
        for section in &sections {
            for field in fields_of(section) {
                let key = format!("{section}.{field}");
                collect_missing(&key, &registry, &mut missing);
            }
        }
        assert!(
            missing.is_empty(),
            "keys Params has that the registry does not: {missing:?}"
        );
        // Every registry key must be a real key: setting it alone in a TOML must parse. This
        // is what catches a registry entry for a key that was renamed or removed.
        for entry in REGISTRY {
            let (section, key) = entry
                .key
                .rsplit_once('.')
                .expect("registry keys are section.key");
            let probe = match entry.kind {
                Kind::Bool => format!("[{section}]\n{key} = true\n"),
                Kind::TriBool => format!("[{section}]\n{key} = true\n"),
                Kind::Integer | Kind::OptionalInteger => format!("[{section}]\n{key} = 1\n"),
                Kind::Float | Kind::OptionalFloat => format!("[{section}]\n{key} = 0.5\n"),
                Kind::Choice(choices) => {
                    format!("[{section}]\n{key} = \"{}\"\n", choices[0])
                }
                Kind::Text | Kind::OptionalPath => {
                    format!("[{section}]\n{key} = \"probe\"\n")
                }
                Kind::IntegerList => format!("[{section}]\n{key} = [1, 2]\n"),
                // A repeating table's probe is one empty entry — enough to prove the key parses
                // as a table array, which is the thing being asserted.
                Kind::Table => {
                    format!("[[{section}.{key}]]\nname = \"probe\"\nduration = 1.0\n")
                }
                // A record carries its own body, so this proves the *fields* still parse and not
                // merely that something table-shaped is accepted.
                Kind::Record(body) => format!("[{section}.{key}]\n{body}\n"),
            };
            let parsed: Result<Params, _> = toml::from_str(&probe);
            assert!(
                parsed.is_ok(),
                "registry names {:?} but Params rejects it: {probe}",
                entry.key
            );
        }

        // No duplicates, which `entry_for`'s first-match would otherwise hide.
        let mut seen = registry.clone();
        seen.sort_unstable();
        seen.dedup();
        assert_eq!(seen.len(), registry.len(), "a key is listed twice");
    }

    /// Every `Choice` must list what the type actually accepts — and reject what it does not,
    /// so an editor cycling through choices can never write an invalid file.
    #[test]
    fn choices_match_the_types() {
        for entry in REGISTRY {
            let Kind::Choice(choices) = entry.kind else {
                continue;
            };
            let (section, key) = entry.key.rsplit_once('.').expect("section.key");
            for choice in choices {
                let toml = format!("[{section}]\n{key} = \"{choice}\"\n");
                assert!(
                    toml::from_str::<Params>(&toml).is_ok(),
                    "{}: choice {choice:?} is rejected",
                    entry.key
                );
            }
            let toml = format!("[{section}]\n{key} = \"no-such-choice\"\n");
            assert!(
                toml::from_str::<Params>(&toml).is_err(),
                "{}: accepts values beyond its listed choices",
                entry.key
            );
        }
    }

    /// The feature switches are the editor's front page; a typo'd flag would quietly demote a
    /// switch to the tuning list, so pin the set.
    #[test]
    fn the_feature_switches_are_the_expected_set() {
        let features: Vec<&str> = REGISTRY
            .iter()
            .filter(|entry| entry.feature)
            .map(|entry| entry.key)
            .collect();
        assert_eq!(
            features,
            vec![
                "bus.battery_voltage_based_pwm_limit",
                "policy.enabled",
                "policy.mode",
                "policy.voltage_adapt",
                "policy.allow_community",
                "safety.battery_empty_shutdown",
                "safety.limp_fall",
                "duck_detector.enabled",
                "person_detector.enabled",
                "object_detector.enabled",
                "chorale.accept",
                "idle.enabled",
                "pickup.enabled",
                "theremin.enabled",
                "laser.enabled",
                "follow.enabled",
                "head_imu.enabled",
                "map.enabled",
                "audio.enabled",
                "audio.greet",
                "audio.pet_detect",
                "media.source",
                "media.quality",
                // The six one-shot buttons. Front-page keys because "what does this button do"
                // is a question somebody asks holding the pad, not while reading tuning docs.
                "pad.a",
                "pad.b",
                "pad.x",
                "pad.y",
                "pad.lb",
                "pad.rb",
                "pad_imu_head_control.enabled",
                "autonomous.enabled",
            ]
        );
    }
}

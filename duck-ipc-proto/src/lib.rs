//! IPC contracts between the robot's services and their clients.
//!
//! Two namespaces over one wire format:
//!
//!  - `update.*` — `updaterd`'s API, spoken by `robotctl` and later `btd`.
//!  - `robot.*`  — `robotd`'s API. Small on purpose: it is what `updaterd` needs in order
//!    to decide whether an update is safe and whether it worked.
//!
//! **Wire format: JSON-RPC 2.0, one object per line (NDJSON), over a unix socket.**
//! Framing is a single newline. Progress is pushed as a JSON-RPC notification, a message
//! with no `id`, so a client that reconnects mid-update resubscribes and keeps receiving
//! them.
//!
//! ```text
//! → {"jsonrpc":"2.0","id":1,"method":"update.apply","params":{...}}
//! ← {"jsonrpc":"2.0","method":"update.progress","params":{...}}   (no id)
//! ← {"jsonrpc":"2.0","method":"update.progress","params":{...}}
//! ← {"jsonrpc":"2.0","id":1,"result":{...}}
//! ```
//!
//! A method and its parameters are always paired through [`Call`]: build a request with
//! [`Request::call`], read one back with [`Request::as_call`]. There is no way to send a
//! method with another method's parameters.
//!
//! Why JSON-RPC, why a unix socket, and what was measured against both:
//! `docs/design/architecture.md` §2.2.
//!
//! Dependencies stay at serde, serde_json and semver. Every service speaks these types,
//! including the ones on the recovery path, so nothing here may pull in http, tar, crypto
//! or an async runtime.

use serde::{Deserialize, Serialize};
use serde_json::Value;

pub const JSONRPC_VERSION: &str = "2.0";

/// Protocol version, exchanged via [`Call::Hello`].
///
/// Bumped on any incompatible change. A peer speaking a different version is refused
/// rather than misparsed — a stale `robotctl` in someone's shell is normal.
///
/// v2 added `HelloResult::revision`. v3 added the `net.*` and `system.*` namespaces. v4 added
/// `system.authenticate`, which a BLE client must now pass before anything else is served — a v3
/// client would otherwise have every call refused with no idea why. v5 added the `pad.*`
/// namespace, which is additive — a v4 client loses nothing by not knowing it — and bumps anyway,
/// because the version's job is to say "these two peers were not built together". v6 added
/// `robot.init` and `robot.relax`, so powering the joints stops being a subcommand that fights the
/// daemon for the motor bus. During prototyping the wire shape simply changes and this bumps; no
/// accommodation is made for peers that predate a field, because there are none in the field yet.
///
/// # The rule, since a bump has consequences and nothing else states them
///
/// **A bump promises nothing in either direction.** It is not "additive unless stated": v5 was
/// additive and v4 was not, and the constant does not distinguish them. Every binary on a board is
/// expected to come from one release, and the install path is what delivers that.
///
/// **No daemon refuses a call because this number differs.** `updaterd` used to refuse `hello` on
/// an exact `!=`. The premise was sound — a bump promises nothing — and the conclusion did not
/// follow from it: what actually breaks a mismatched peer is a *route it cannot reach* or a
/// *parameter shape that moved*, and each of those refuses itself, by name, on the one call that
/// cannot be served. A gate on the handshake fired on all of them instead, including the calls that
/// were perfectly serveable and including `update apply`, which is how a skew ends. The difference
/// is now *reported* — in `updaterd`'s journal, and in [`HelloResult::api_version`] for a client to
/// compare against its own — and refused nowhere. See `updater/src/ipc.rs`.
///
/// **What refuses instead, and it is narrower on purpose.** A method this release does not have is
/// [`code::METHOD_NOT_FOUND`] naming the method ([`Request::as_call`]). A member of `params` this
/// release does not know is [`code::INVALID_PARAMS`] naming the member, because every params type
/// denies unknown fields — which is the strictness the handshake was reaching for, moved to where it
/// can tell a changed call from an unchanged one. Both were wanted regardless of the gate: v7 added
/// `ApplyOptions::from_dir`, and an older `updaterd` that merely *ignored* it would have installed
/// from its configured source while the operator believed they were sideloading a directory. Silence
/// was the danger there, not disagreement. It reaches only forward — a daemon built before this
/// cannot refuse what it was already ignoring — which is one more reason the bump is still worth
/// making.
///
/// **What a bump therefore costs.** Two peers from different releases are still not interchangeable:
/// a method whose shape moved will fail. It fails on that method now rather than on the handshake,
/// and for the few seconds after an update it costs nothing at all — `robotctl` is a symlink into
/// `current`, so it follows the new release immediately, while `updaterd` is mid-restart of itself.
/// A client that is *persistently* older is a copy taken from somewhere other than
/// `/usr/local/bin/robotctl`.
/// # v7 — `ApplyOptions::from_dir`
///
/// First ships in 0.5.0, which is therefore the version a board has to be on before
/// `robotctl update apply --from` can put anything there.
///
/// **It bumps even though `from_dir` is an optional field an older daemon would happily parse.**
/// That is the reason to bump rather than a reason not to: serde ignores what it does not know, so a
/// v6 `updaterd` would accept `update.apply --from /some/dir` and quietly install from its
/// *configured* source instead — a mirror of the release the operator meant to sideload, or nothing
/// at all.
///
/// Refusing the call outright is what the handshake used to be for, and it is now the params
/// decoder's job: an unknown member of `params` is an [`code::INVALID_PARAMS`] naming the member. A
/// v6 daemon predates that and still ignores the field, which is exactly why the bump stays — it is
/// the honest label for two peers that do not share a release.
/// # v8 — `pad.input`
///
/// A namespace addition of the kind v5 was, and it bumps for the same stated reason: the constant
/// says "these two peers were not built together", not "nothing you knew has changed".
///
/// **What it costs here is smaller than usual, and worth being precise about.** The new method is
/// served by `padd` on a socket of its own, so no existing client loses anything by not knowing it,
/// and a `robotctl` that asks an older `padd` for it finds no socket at all rather than a refusal.
/// The bump lands on nothing that refuses: it records that two peers differ, and the rule that every
/// binary on a board comes from one release is kept by the install path rather than by a handshake.
///
/// # v9 — the skill intents
///
/// `robot.do` (ground pick, kicks, sit↔stand, roulade), `robot.pose` (standing body pose),
/// `robot.mouth`, `robot.shutdown` (sit, then power off) and `robot.mode` (walk vs roller),
/// ported from `microduck_runtime`; `robot.enable` gains `toggle`, the pad's Start
/// evaluated robot-side. Additive, and bumps anyway, per the rule above.
///
/// # v10 — `robot.sound`
///
/// The robot's voice: play a voice-bank tag (chirp, greet, coo, ...), with `wheee` as a
/// held ride the client keeps alive per tick. Additive, same rule.
///
/// # v11 — `tof.stream`
///
/// The head ToF sensor's 8×8 depth frames, served by `tofd` on its own socket. A new
/// namespace, like `pad.*` was: nothing existing changes shape, and a client built before
/// this simply never asks.
///
/// # v12 — `robot.look`
///
/// Gaze as a point instead of joint angles: `robot.head`'s doc always promised both forms,
/// and this is the second one — the daemon runs the IK and answers with the joints it chose.
///
/// # v14 — `robot.chorale`, `chorale.*`
///
/// Several ducks singing one piece in four parts, synchronised over BLE advertisements with no
/// shared clock. `robot.chorale` is the switch; the `chorale.*` namespace is how `btd` — which owns
/// the radio — and `robotd` — which owns the behaviour and the voice — divide the work. Additive:
/// a client that never asks is unaffected, and `chorale.*` is between daemons rather than for
/// clients at all.
///
/// # v13 — `robot.theremin`
///
/// The head ToF becomes an instrument: a hand's distance is the pitch, and the mouth opens
/// with it. Additive, same rule as every method before it — plus an optional `theremin`
/// block in `robot.state`, absent while the instrument is down, so a client from v12 sees
/// exactly the frame it saw before.
///
/// # v15 — `robot.setMode`
///
/// Walk and roller stop being a startup constant: the mode can be switched while the robot runs,
/// which is what the gamepad's held D-pad up does. Additive as a method — but `robot.mode`'s
/// answer, and the policy names in the `robot.subscribe` acknowledgement, can now *change* during
/// a session. A client that read either once and cached it forever was already making an
/// assumption this method breaks; nothing about a frame's shape changes.
///
/// # v16 — `update.show`
///
/// The per-run update transcript: what `updaterd` actually did, phase by phase, with the
/// manifest it verified, the hook output it collected and the units it restarted. Additive
/// as a method — a client that never asks is unaffected — and `update.log`'s entries gain a
/// `run` number pointing at one, which an older client ignores as an unknown member because
/// results are not `deny_unknown_fields`. An older `updaterd` answers `update.show` with
/// [`code::METHOD_NOT_FOUND`] naming it, which is the designed skew behaviour rather than a
/// handshake refusal.
///
/// # v23 — `account.*`
///
/// A robot can belong to a Hugging Face account, which is the thing that has to be true before it
/// can be reached from outside its own LAN: the robot's relay proves to a rendezvous service that
/// it belongs to an account, the service shows a client only its own robots, and those two
/// together are the authorisation a bridged session arrives with. Nothing about the *robot's* own
/// gate changes — there still is not one — see `docs/design/remote-access-design.md` §7.
///
/// Additive as methods, and `updaterd` serves them for the reasons `policy.*` is there: it is the
/// daemon with a network stack, and the credential it stores is also what would reach a private
/// Hub repo. An older `updaterd` answers [`code::METHOD_NOT_FOUND`] naming the method, which is
/// the designed skew behaviour rather than a handshake refusal.
///
/// **`account.login` answers with a code rather than with a token**, and that shape is not an
/// implementation detail: the flow is RFC 8628, so somebody has to read a short code and approve
/// it in a browser, and the client that showed them the code may well be gone by the time they
/// do — a phone that opens a browser backgrounds itself, and iOS then tears the GATT link down.
/// So `login` returns immediately, `updaterd` owns the waiting, and `status` is what a client
/// comes back to. A login that reported success by holding the connection open would work on a
/// laptop and fail on the device it is for.
///
/// # v22 — `robot.skills`, `robot.setSkill`, `robot.removeSkill`
///
/// The last thing in the policy path a terminal on the robot could reach and nothing else could.
/// `[[policy.skill]]` is a repeating table, so `robotctl policy add` wrote it directly — there
/// was no method to route, and a remote client could fetch a policy and fill a *slot* with it but
/// never make it answer to `robot.do` by name.
///
/// `robotd` writes the file and reloads itself, so one call is the whole operation. The
/// alternative was a client writing and then remembering `robot.reloadPolicies`, and one that
/// forgot would leave a robot whose config and behaviour disagree until the next restart.
///
/// [`SkillParams`] is the same shape read and written, and every optional field means "the
/// default for this" — so a client may list, change one field and send it back. An entry that
/// already exists supplies whatever the call leaves out.
///
/// [`SkillsResult`] also carries `built_in`: the names `robot.do` answers to that are not table
/// entries, because the daemon drives them itself. A client listing what a robot can do needs
/// both, and `policies.skills` alone omitted two of the five the pad ships bound to — the same
/// trap `do_names` exists to close on the robot side.
///
/// # v21 — `pad.bindings`, `pad.bind`
///
/// Which button runs which skill stops being a thing only somebody at a keyboard on the robot can
/// change. `robotctl pad bind` edited the config file directly, so unlike every other command it
/// had no wire surface at all and routing could not help.
///
/// **Two methods in `pad.*` that `configd` does not serve.** The rest of that namespace is about
/// the radio and is `configd`'s; a binding is about what a button does to the robot, and checking
/// a name needs the skill list, which only `robotd` has. Routing is per method throughout, so
/// this costs nothing — `policy.*` and `robot.loadPolicy` already split one concept across two
/// daemons the same way. An older `updaterd` or `configd` reached by mistake answers
/// [`code::METHOD_NOT_FOUND`] naming it.
///
/// Additive as methods. `pad.bind` is the first call on either radio transport that **writes the
/// config file**, and it has to be: `padd` re-reads `[pad]` every second, so a binding held in
/// memory would be reverted before the caller let go of the phone. That also means it needs no
/// reload and no restart.
///
/// # v20 — `robot.policies` carries the skills
///
/// One field, and it is what makes any of this usable from something that is not `robotctl`:
/// which one-shot skills a robot has is config now, so a client cannot assume a list and cannot
/// offer a "bow" button without being told there is a bow. The names were already published in
/// `robot.subscribe`'s acknowledgement, but that is a 50 Hz stream and the question is asked
/// once — the wrong shape for a phone, and BLE deliberately does not route it.
///
/// Additive: a client that ignores the field is unaffected, and an older `robotd` omits it,
/// which deserialises to empty rather than failing because results are not
/// `deny_unknown_fields`. A client reading an empty list should treat it as "this robot did not
/// say" rather than "this robot has no skills" — the same distinction `unavailable` draws for
/// the gait.
///
/// # v19 — `policy.*` and `robot.reloadPolicies`
///
/// The official policy set stops needing a daemon release to change. `policy.check` asks the Hub
/// what revisions exist against the one installed, `policy.install` fetches one, and
/// `robot.reloadPolicies` is how the thing that swapped the set tells `robotd` to re-read it —
/// necessary because installing a set swaps a symlink *underneath* unchanged paths, so
/// `robot.loadPolicy` would correctly conclude there was nothing to do.
///
/// Additive as methods. `policy.*` is the first namespace `updaterd` serves that is not
/// `update.*`, and it is there rather than in `robotd` because it needs a network stack, and not
/// in `robotctl` because that must not link one. See `docs/design/policy-channel-design.md` §8.
///
/// # v18 — `robot.policies`, `robot.loadPolicy`
///
/// Which `.onnx` fills a slot stops being a restart-only decision: a policy can be swapped into
/// one slot while the robot runs, and dropped again, without editing a file by hand. Additive as
/// methods, and the state they expose was previously unavailable at all rather than available in
/// another shape, so nothing an older client reads changes meaning — the policy names in the
/// `robot.subscribe` acknowledgement could already change mid-session as of v15.
///
/// **`robot.loadPolicy` persists.** A slot is `[policy] <slot>` in `robotd.toml` and nothing
/// else, so the daemon writes the key before it queues the swap and a gait chosen over the wire
/// is the gait the robot boots into. Worth stating on the wire rather than only in the daemon,
/// because it is the difference between a call a client offers as "try this" and one it offers
/// as "use this" — and the undo is the same method with no path, not a restart.
///
/// An older `robotd` answers either with [`code::METHOD_NOT_FOUND`] naming the method, which is
/// the designed skew behaviour and not a handshake refusal. See
/// `docs/design/policy-channel-design.md` §8.
///
/// # v17 — a unit state that can say "crash loop"
///
/// [`UnitState`] gains `Restarting` and `Failed`, which `system.services` can now answer with.
/// Not additive in the way a new method is: an older client deserialising a `Vec<ServiceUnit>`
/// rejects a member it has no variant for, and `robotctl` reads that reply with `.ok()` — so an
/// older `robotctl` against this `configd` prints no `units` block at all rather than a wrong one.
/// Both come out of the same release and an apply restarts both, so the skew lasts as long as the
/// update does; a board left mid-update sees a missing block, not a lie.
///
/// # v24 — a clock every stream shares, and what a map needs from the robot
///
/// Three additive fields and one read, for a mapper that pairs a camera frame with the joint
/// angles and depth cells of the same instant (`docs/design/robotd-design.md` §mapping):
///
/// - [`RobotState::t_ns`] and [`TofFrame::t_ns`] are the same `CLOCK_MONOTONIC`, nanoseconds,
///   so a sample from `robotd` and a frame from `tofd` can be put on one axis without guessing
///   the offset between two daemons' start times. `t` and `at_us` stay as they were.
/// - [`RobotState::imu`] is the trunk IMU as the loop sees it: gyro and orientation, not only
///   the projected gravity [`SafetyState`] already carried. [`RobotState::frames`] is the
///   camera and ToF sensor pose in the trunk frame, from the same head FK `robot.look` uses —
///   published so no client has to carry a copy of the kinematics.
/// - `robot.model` ([`ModelResult`]) answers the static geometry those poses are stated in.
///
/// `mediad`'s `media.video` answer gains `mono_ns` and `real_ns`, the two clocks read at the
/// same instant, so a peer can put RTP timestamps (whose RTCP sender reports are wall-clock)
/// onto the same monotonic axis. Additive everywhere: an older client ignores fields it does
/// not know, and an older daemon leaves them at their defaults (zero, or absent).
///
/// # v25 — the whole skeleton's pose, for a viewer
///
/// [`RobotState::skeleton`] carries every body's pose in the trunk frame this tick, and
/// [`ModelResult::skeleton`] the matching static tree (each link's name and parent). Together they
/// let a viewer draw the robot moving for real — the full kinematics, of which
/// [`RobotState::frames`] (camera, ToF, head IMU) is a few leaves — without carrying a copy of the
/// kinematics, the same reason `frames` and `tof_beams` come from the robot. Both from the same FK
/// `robot.look` uses. Additive: the `Vec`s are empty from a daemon predating it.
///
/// # v26 — `system.logs`
///
/// The tail of one daemon's journal, over the wire. Until now the answer to "what did it say
/// before it stopped" was `journalctl` over ssh, which needs a network the robot may not have and
/// an address a phone has no way to reach — so the one question support asks first was the one
/// question the wire could not answer.
///
/// Additive as a method, and narrow on purpose: a unit from a fixed list, a line count, and which
/// boot. Not a `journalctl` command line — see [`LogsParams`] for why that boundary is where it is.
///
/// An older `configd` answers [`code::METHOD_NOT_FOUND`] naming the method, which is the designed
/// skew and not a handshake refusal: a new `duckctl` against a robot on an older release reports
/// that the robot is too old rather than failing obscurely.
///
/// # v28 — `detector.*`
///
/// The duck detector leaves the release the way the policies did at v19: `mediad` reads it from
/// `/opt/robot/detector/current`, the release's postinstall hook seeds that from a pinned Hub
/// revision, and `detector.check` / `detector.install` are how a board asks what exists and
/// moves to it — `policy.check` / `policy.install` with a different root, answered by the same
/// daemon for the same reason (it has the network stack). An install restarts `mediad`, which is
/// where the model is loaded, and says whether that took.
///
/// Additive as methods; the parameters and answers are the policy set's own types.
///
/// # v27 — the pad's IMU, on the pad tap
///
/// Three more [`PadReport`] variants: a pad's inertial unit as a second evdev node beside the one
/// that drives, its samples, and its going away. The "Pro Controller" Switch clones ship a
/// six-axis IMU and the kernel's `hid-nintendo` exposes it as a separate accelerometer device
/// under the same HID parent; an Xbox pad has none and a subscriber never sees the variants.
///
/// A new variant on a tagged enum is what a robotctl built before it cannot decode, which is the
/// one reason this is a bump rather than a note: the tap is still `padd`'s own socket, and every
/// other client is untouched.
/// # v30 — `homed`, so a client can wait instead of guessing
///
/// One `Option<bool>` on [`PoliciesResult`]. `robot.do` refuses a skill while the robot is on its
/// way to its home pose, and that refusal is a second old and resolves by itself — but from the
/// wire it is `accepted: false` and a sentence, indistinguishable from "press Start on the pad",
/// which stays true until somebody acts. A client that installs a policy triggers a reload,
/// the reload sends the robot home, and the `robot.do` that follows is refused by the client's own
/// previous call. Without this the only ways out are matching on the reason string or retrying
/// blindly through refusals that will never clear.
///
/// `None` is "this robot does not say", which is what an older `robotd` sends and what a client
/// must fall back from rather than read as `false`.
/// # v31 — `sitting`, because "stand up" is two calls
///
/// One more `Option<bool>` on [`PoliciesResult`], beside `homed` and for the same reason: a client
/// choosing what to send needs the robot's answer rather than its own guess. A duck on its feet
/// stands with `robot.init`; a duck in its seat is held there by the `sit_toggle` latch, and
/// `init` argues with that rather than winning. Without it a client either guesses — sitting a
/// standing duck down every other press — or asks somebody to reach for the pad, which is what the
/// playground did.
/// # v32 — a status that can say "degraded"
///
/// Two fields on [`ComponentStatus`], beside `healthy`, which was a boolean answering a
/// three-way question. `updaterd` asks `robotd` for a verdict and gets one of five; the health
/// gate sorts them into *commit* (healthy, degraded) and *revert* (unhealthy, unreachable,
/// unreadable), which is the three-way question `updater-design.md` §8 states. Status collapsed
/// all four non-healthy verdicts into `healthy: false`, so a bench board with no servo power —
/// a release the gate had just committed, running correctly — was indistinguishable on the wire
/// from a robot whose control loop was dead.
///
/// That cost real time: it is how a rolled-back release was read as having been rolled back over
/// its policy set. §4.1 asks of this route that "the app must be able to see 'daemon unhealthy,
/// version X, last update failed'", and the app could not.
///
/// Both default, so an older `updaterd` reads exactly as it did before: `degraded` false is the
/// strict verdict, and `reason` absent is "it did not say".
/// # v33 — what the heat is costing, beside the temperature
///
/// One `Option<CpuThrottle>` on [`HealthResult`], beside `cpu_temp_c`. A board reported as
/// "96 °C" reads as a warm robot; the same board is in fact pinned to 408 MHz of 1800 by the
/// thermal governor, which is the sentence that explains a duck walking badly. Without it the
/// clock ceiling is only reachable by sshing to the robot and reading `sysfs` — which is not
/// something the one command a human already runs should send them away to do.
///
/// `None` is "this robot does not say": an older `robotd`, or a board with no `cpufreq` sysfs.
/// # v34 — what a policy is, on the line that lists it
///
/// `description` and `preview` on [`PolicySearchHit`]. A search answered with `org/name`, an
/// origin and a like count, which is enough to install something and not enough to choose it:
/// every hit is somebody's `microduck-<something>`, and the name was the whole of what a person
/// had to go on. The description was already in the manifest, already read on the fetch path and
/// already shown by the policy playground — a list of policies is where it is wanted, and a
/// search that makes someone install a policy to find out what it does is why it is here now.
///
/// Both are absent from an older `updaterd` and neither needs a fallback: a client with no
/// description shows the id, which is what it showed before.
///
/// # v35 — when the update source last answered
///
/// One `Option<i64>` on [`ComponentStatus`]. `update.status` says when each component's update
/// source last answered with a manifest that verified, so a robot that has stopped reaching its
/// source stops looking up to date: a failed check left the installed release and no error, which
/// is what a robot with nothing to install looks like.
///
/// Absent is "it has not answered since this robot started recording", which is what an older
/// `updaterd` sends and what a client must not read as a fresh check.
///
/// # v36 — measured joint velocity and load, on the state stream
///
/// [`RobotState::velocities`] and [`RobotState::currents_ma`]: the two blocks the control loop has
/// read beside position on every tick and never published. Neither is recoverable from outside
/// the daemon — differencing `joints` across a decimated subscription is not a velocity, and
/// present current is the only measure of external force this robot has. Additive, on the rule
/// `odom` set: absent from a daemon predating it, and absent stays distinguishable from zero.
///
/// Absent is also what a backend with nothing to measure sends — `--fake` has no servos — and
/// what a robot with `[control] publish_velocity_and_load` off sends. A client that reads absent
/// as "not told" rather than as zero handles all three without having to know which.
///
/// # v37 — how the last check of the update source went
///
/// [`ComponentStatus::last_check_attempt`]: when the last check ran, and the error if it got no
/// answer. v35 made "never answered" visible, and it was two states: checks that keep failing, and
/// an `updaterd` that has not run its first check yet — every board for the minute after it
/// starts, including the one right after the update that brought v35 in. Both warned. The attempt
/// tells them apart, and its error is what the warning was pointing at the journal for.
///
/// # v38 — which servos are missing, while the bus is coming up
///
/// [`BusHealth::missing`]: the servo IDs that did not answer the last ping round while `robotd`
/// waits for the bus. A robot with three servos unplugged reported "no robot on the motor bus",
/// which is the wording for servo power being off, while the daemon's own log named the three.
/// Additive: absent from an older `robotd`, and an empty list reads as "not told", which is what
/// the old wording assumed anyway.
///
/// # v39 — `robot.rest`
///
/// [`method::ROBOT_REST`]: `robot.shutdown`'s sit and rest pose, ending in torque off and a servo
/// reboot instead of a power-off. The pad's held Select, released before the power-off threshold.
/// A new route: a `robotd` predating it answers METHOD_NOT_FOUND, by name.
///
/// # v40 — `robot.flashlight`
///
/// [`method::ROBOT_FLASHLIGHT`]: the beta board's RGB LED as a flashlight, on, off or toggled, in
/// one of the seven colours three on/off channels make. The pad's Home button toggles it. A new
/// route: a `robotd` predating it answers METHOD_NOT_FOUND, by name.
///
/// # v41 — an IMU board that does not answer, while the bus is coming up
///
/// [`ImuHealth::missing`]: every servo answered and the IMU board did not. The first combined read
/// then failed on every attempt, and `robot.health` said "no robot on the motor bus" — the wording
/// for servo power being off — about a robot whose fifteen servos had just answered their pings.
/// Additive: absent from an older `robotd`, and `false` reads as "not told", which is what the old
/// wording assumed anyway.
///
/// # v42 — the vet book
///
/// [`method::ROBOT_VETBOOK`] and [`method::ROBOT_VETBOOK_NOTE`]: the robot's lifetime record —
/// hours on, distance walked, falls and pickups, every servo `robotd` has adopted and how long
/// the one before it lasted, and dated notes ([`vetbook`]). New routes: a `robotd` predating them answers METHOD_NOT_FOUND, by name.
///
/// # v43 — sharing the vet book
///
/// [`method::VETBOOK_SHARE`]: `updaterd` publishes the vet book to a public dataset on the signed-in
/// Hugging Face account, `<user>/<robot name>-vetbook`, and answers with the link to its card
/// ([`VetbookShareResult`]). A new route: an `updaterd` predating it answers METHOD_NOT_FOUND.
///
/// # v44 — records from every sensor
///
/// [`method::ROBOT_VETBOOK_TALLY`]: another daemon's counts and personal records — photos taken,
/// laser sweep, nearest object — merged into the vet book by `robotd`, which owns it. The book
/// gains three maps for them ([`vetbook::Life::tallies`], `highs`, `lows`), additive: an older
/// book loads with them empty. A new route: a `robotd` predating it answers METHOD_NOT_FOUND.
///
/// # v45 — the vet book gallery
///
/// [`VetbookShareParams::listed`]: a share can ask to be listed in the `microduck-vetbook` Space's
/// gallery, where anybody can browse, search and sort the ducks whose owners said yes. Additive:
/// absent, or sent to an `updaterd` predating it, the book is shared unlisted — the card's link
/// works as before and the duck stays out of the gallery.
///
/// # v46 — updating the OS
///
/// [`method::OS_STATUS`], [`method::OS_CHECK`], [`method::OS_APPLY`] and [`method::OS_SWITCH`]:
/// the A/B root filesystem, installed by RAUC, as distinct from the daemon release `update.*`
/// installs. Served by `updaterd`, which hands the work to the image's `microduck-osupdate`
/// ([`OsStatus`]). New routes: an `updaterd` predating them answers METHOD_NOT_FOUND, and a board
/// whose image has no A/B slots answers [`code::NOT_SUPPORTED`].
///
/// # v47 — anonymous usage data
///
/// [`method::TELEMETRY_STATUS`] and [`method::TELEMETRY_SET`]: whether the robot shares anonymous
/// usage data, and the owner's switch for it ([`TelemetryResult`]). New routes: an `updaterd`
/// predating them answers METHOD_NOT_FOUND — and sends nothing, so a client may read that as off.
///
/// # v48 — hardware that goes quiet on a running robot
///
/// [`BusHealth::missing`] and [`ImuHealth::missing`] are no longer only about the bus coming up.
/// During a run of failed reads `robotd` pings every servo and the IMU board and fills them the
/// same way, and `robot.health` reports **degraded** naming what went silent — the verdict the
/// same robot got on its next boot — rather than unhealthy, which is the verdict that blames the
/// release. A run in which every device still answers its ping stays unhealthy. Same fields, same
/// shapes: an older reader prints the read failures and does not see the names.
///
/// # v49 — a release left live after it failed
///
/// [`Outcome::Stuck`]: the update log's entry for a release that failed its gate and stayed live —
/// automatic rollback off, or a revert that itself failed. These were filed as `Aborted`, which
/// means nothing changed, and `robotctl update log` printed them as "refused". An older client
/// cannot parse a log holding one; an older `updaterd` skips the line.
///
/// # v50 — the remote-session check sees WebRTC peers
///
/// `os.apply` and `os.switch` are permitted over WebRTC. The preflight's remote-session check,
/// which `robotd` used to answer with a constant `false`, now counts `mediad`'s WebRTC peers
/// ([`read_webrtc_peers`]): `update.apply`, `os.apply` and `os.switch` are refused with the new
/// [`code::SESSIONS_CONNECTED`] while one is connected, unless `interrupt_sessions` is set. A request made
/// over WebRTC by the only peer connected is exempt. `robot.remoteSessionActive` is gone; it was
/// `updaterd`'s question, refused to every client.
///
/// # v51 — which pads were in pairing mode
///
/// `candidates` on [`PadPairResult::Failed`]: an `ambiguous` refusal lists the pads it saw, so a
/// client can offer them and pair one by `mac`. Additive: an older `configd` omits it, which
/// reads as an empty list, and a client that does not know it ignores it.
///
/// # v52 — laser tracking
///
/// [`method::ROBOT_LASER_TRACK`] switches laser tracking on or off, and [`RobotState::laser`]
/// carries what it sees while it is on — absent otherwise, so an older client reads the frame it
/// always did. Underneath, `robotd` subscribes to `mediad`'s local [`method::MEDIA_LASER`] on
/// [`socket::MEDIA`]: a `mediad` older than this refuses that method, and the answer to
/// `robot.laserTrack` says so rather than tracking nothing.
///
/// # v53 — the impact guard
///
/// [`RobotState::impact_guard`]: what ROBOTIS's impact guard firmware is doing on each servo, for
/// recording a robot that runs it. Additive: absent from an older `robotd`, and from a robot whose
/// servos have no guard.
///
/// # v54 — ssh on wifi over BLE (daemon 0.20.0 only)
///
/// `system.openWifiSsh`: configd opened ssh on wifi until reboot when asked over the secure BLE
/// session. Shipped in daemon 0.20.0 and withdrawn in the next release (v55 below).
///
/// # v55 — `system.openWifiSsh` withdrawn
///
/// ssh on wifi stays a decision made with the robot open: over the head's USB-C link
/// (`sudo touch /run/microduck-ssh-wifi`, microduck_yocto#110) or by flashing the dev image. Once
/// opened, the login is the shared operator password, so an opening from a phone in Bluetooth range
/// put a root-capable account on the network for anyone on it. A v54 client asking a v55 configd is
/// refused by name; nothing else on the wire changed.
///
/// Since daemon 0.22, a 5 s hold of the face button (behind a hole, so it takes a pin) opens it
/// for 30 minutes too: hands on the robot, which is the line BLE crossed. `configd::wifi_ssh` owns
/// it; it is not on the wire, so the API version is unchanged.
///
/// # v56 — writing a tag
///
/// [`method::NFC_WRITE`]: `nfcd` writes a text onto the next NTAG touched to the reader, on its
/// own socket [`socket::NFC`] — the first call `nfcd` answers rather than makes. An older `nfcd`
/// has no socket, so the call fails to connect rather than being refused by name.
///
/// # v57 — a join's progress
///
/// [`NetStatusResult::joining`]: while a `net.connect` is in flight, `net.status` says which
/// network it is joining and how far it has got, so a client can show progress instead of a 45s
/// spinner. Additive: absent from an older `configd`, and whenever no join is in flight.
///
/// # v58 — soccer mode
///
/// [`method::ROBOT_SOCCER`] switches soccer mode — the pad's bumpers kick — and, on top of it,
/// autonomous soccer, where the robot finds a purple ball, walks to it and kicks it.
/// [`RobotState::soccer`] carries what it is doing while soccer mode is on, and
/// [`ModeResult::soccer`] says whether it is, so a pad daemon that already polls `robot.mode`
/// learns of a switch made from elsewhere — an NFC tag. Underneath, `robotd` subscribes to
/// `mediad`'s local [`method::MEDIA_BALL`]; a `mediad` older than this refuses it, and the soccer
/// block's `camera` line says so. All additive.
///
/// # v59 — `map.*`, the onboard map
///
/// A new service, `mapd`, on [`socket::MAP`]: [`method::MAP_STATUS`], [`method::MAP_STREAM`],
/// [`method::MAP_GRID`] and [`method::MAP_WIPE`] — where the robot is in its own map, and the map.
/// New routes: a release predating `mapd` has no socket to answer them, and a transport that
/// forwards them says so by name.
///
/// # v60 — the autonomous brain: who is driving, what the duck hears, a head that moves fast
///
/// Five additions, all for `autod` (`docs/design/autonomous.md`), all optional on the wire:
///
/// - [`HelloParams::client`]: a client may name itself. `robotd` remembers the name for that
///   connection.
/// - [`MoveState::source`]: the name of the client whose `robot.move` is in the twist slot. It is
///   how the brain sees a pad that has taken over, since `robotd` arbitrates nothing.
/// - [`RobotState::hearing`]: petting, and counters of the noises and voices the microphone heard.
///   These never left `robotd` before.
/// - [`HeadParams::alpha`]: a per-intent head smoothing rate, for motion faster than
///   `[control] head_alpha` lets through.
/// - [`method::ROBOT_AUTONOMOUS`]: the switch the brain obeys, held by `robotd` and read back in
///   [`ModeResult::autonomous`] and [`RobotState::autonomous`]. `[autonomous] enabled` is only
///   its value at boot, so an NFC tag can switch the duck on without writing the config. A v59
///   `robotd` answers it METHOD_NOT_FOUND, by name.
///
/// Install consequences, both directions:
///
/// - **A v59 `robotd` refuses** a `hello` carrying `client`, and a `robot.head` carrying `alpha`,
///   with `INVALID_PARAMS`. `padd` logs the refused hello and drives on, and `autod` sends `alpha`
///   only to a robot that answered its hello with 60 or later. On such a robot, a brain cannot see
///   a pad take over, so it would fight the pad. That is the consequence of a half-updated robot:
///   updating moves every daemon together.
/// - **A v59 client reading a v60 robot** ignores the new fields; nothing it reads changed.
///
/// # v61 — reading a tag
///
/// [`method::NFC_READ`]: `nfcd` reads the next tag touched and says what is on it, on the same
/// socket as [`method::NFC_WRITE`]. A v60 `nfcd` answers it METHOD_NOT_FOUND, by name; nothing
/// else on the wire changed.
///
/// # v62 — the flashlight's brightness, and the battery's PWM cap
///
/// [`FlashlightParams::brightness`]: how bright, 0 to 1 of the LED's full brightness, so the light
/// can be on without dazzling the person it points at. Absent is full, as before, and is not sent:
/// a client that does not set it still works against an older `robotd`, which refuses the field by
/// name when one does. A board whose LEDs are on/off only (the beta's GPIO expander) lights any
/// brightness above zero fully.
///
/// [`HealthResult::goal_pwm`]: the Goal PWM `robotd` writes when
/// `bus.battery_voltage_based_pwm_limit` is on. Optional and absent when off, so a v61 client
/// reading a v62 robot ignores it and a v62 client reading a v61 robot shows nothing. (Numbered
/// v62 on `main` and on the photo branch both; merged here under one heading.)
///
/// # v63 — `bwep`
///
/// [`SoundTag::Bwep`]: a tiny cute retch, which the photo sequence plays as the robot lets go of
/// the e-ink display in its beak. An older `robotd` refuses the tag as unknown; its voice bank is
/// re-rendered on install (bank v6) so the robot has the sound in its own voice.
///
/// # v64 — `photo.list`, `photo.get`, `photo.delete`
///
/// [`method::PHOTO_LIST`], [`method::PHOTO_GET`] and [`method::PHOTO_DELETE`]: the photos the photo
/// sequence keeps in `/var/lib/robot/photos`, listed, read a chunk at a time — the picture or a
/// small preview of it — and deleted, so a phone can show and keep them. Answered by `nfcd`,
/// which takes them. An older `nfcd` answers METHOD_NOT_FOUND, by name.
///
/// # v65 — the pad's battery
///
/// [`Pad::battery`]: how full the connected pad's battery is, and whether it is charging, on
/// `pad.status`. `padd` asks the pad and writes [`pad_battery::FILE`]; `configd` reads it. Optional
/// and absent when unknown — a pad that is not a Nintendo one, a `padd` too old to ask, a reading
/// gone stale — so a v64 client reading a v65 robot ignores it, and a v65 client reading a v64
/// robot shows nothing.
///
/// # v66 — the speaker volume
///
/// `robot.volume` reads the speaker level and `robot.setVolume` sets it ([`VolumeParams`],
/// [`VolumeResult`]): a percentage, written to `[audio] volume` and to the codec's mixer at once,
/// so it is heard as it is set and kept across a restart. An older `robotd` answers
/// METHOD_NOT_FOUND, by name.
///
/// # v67 — every switch in `robot.mode`, and the play modes over Bluetooth
///
/// [`ModeResult::laser`], [`ModeResult::theremin`] and [`ModeResult::flashlight`]: `robot.mode`
/// says which of the robot's switches are on, so a phone on Bluetooth — which has no
/// `robot.state` stream — can show the one game the duck is playing. Absent while off, so a v66
/// client reading a v67 robot ignores them, and a v67 client reading a v66 robot reads them off.
///
/// `btd` now routes `robot.mode`, `robot.laserTrack`, `robot.soccer` and `robot.autonomous`, as
/// well as `robot.theremin` and `robot.flashlight`. A route opening, not a wire change: an older
/// `btd` refuses them with PERMISSION_DENIED, by name, which is how the app tells.
///
/// # v68 — `photo.take`
///
/// [`method::PHOTO_TAKE`]: the photo sequence asked for from a phone — the pose, the flashlight
/// countdown and the picture, kept with the others in `/var/lib/robot/photos`, without the e-ink
/// display the tag's sequence ends with. No params; [`IntentResult`] once it has started, so a
/// client watches [`method::PHOTO_LIST`] for the picture. Answered by `nfcd`; an older one answers
/// METHOD_NOT_FOUND, by name, which is how a client tells a robot that cannot.
///
/// # v69 — seated skills
///
/// [`SkillParams::entry_pose`] and [`PolicyFetchResult::entry_pose`]: the pose a skill starts
/// from, `"standing"` or `"seated"`, and the only one the robot will start it in. A seated skill
/// runs from the seat and hands the seat back; a standing one is refused from the seat as every
/// skill was. Absent means standing on both, so a v68 client reading a v69 robot sees every skill
/// as before, and a v69 client writing to a v68 robot is refused for the unknown field — by
/// `deny_unknown_fields` on `SkillParams`, which names it — rather than seeing a seated skill
/// silently stored as standing.
///
/// # v70 — the chorale beacon carries its performance
///
/// [`ChoraleBeacon`] grew [`ChoraleBeacon::conductor`], [`ChoraleBeacon::round`] and
/// [`ChoraleBeacon::timed`], and every singing duck — not only the conductor — now advertises one.
/// The over-the-air layout changed with it, under a new tag (`0xC1`): **a duck on v69 or older does
/// not hear a v70 duck, nor the reverse,** so every duck that should sing together needs this
/// release. On the socket the new fields default when absent, so `btd` and `robotd` — which ship
/// together — tolerate each other either way.
///
/// # v71 — more than one detector, and following what they see
///
/// The detector stops being only the duck's. `robotd_params::DETECTORS` names each one (`duck`,
/// `person`) and the Hub repo it comes from, and every place that said "the duck detector" now
/// takes a name:
///
/// - [`DetectorSelect`] on [`method::DETECTOR_CHECK`] and [`DetectorInstallParams::detector`] on
///   [`method::DETECTOR_INSTALL`]: which detector. Absent is `duck`, so a v70 client asks what it
///   always asked. A v71 client naming one to a v70 `updaterd` is refused for the unknown field.
/// - [`method::MEDIA_DETECT`]: the laser's local subscription, for the neural detectors — one
///   [`ObjectsSeen`] per look, each object labelled and carrying the camera rays of its box's
///   centre and foot. Its client is `robotd`'s follower; an older `mediad` refuses the method.
/// - `label` on each box of `media.detections`, the console's overlay: additive.
/// - [`RobotState::follow`]: what the follower sees and does while it is on (`[follow]`). Absent
///   otherwise.
///
/// # v72 — the laser dot is a core with a red halo
///
/// [`LaserDetectParams`] judges a dot by its saturated core and the red ring around it, not by
/// its brightest red pixel (#633): `y_min`, `min_pixels`, `max_pixels` and `radius_px` are gone,
/// and `core_y`, `core_min`, `core_max`, `min_red` and `min_contrast` are new. Local to the robot
/// — `robotd` asks, `mediad` answers, and they ship together — so a mismatched pair can only be a
/// half-installed update: an older `mediad` refuses the new keys by name, and `robotctl
/// laser-track` shows the refusal. [`LaserDot`] grew `red` and `contrast`, absent from an older
/// `mediad`, and `peak_yuv` is now the halo's colour.
///
/// # v73 — the owner's say over automatic OS updates
///
/// [`method::OS_SET`]: whether the robot installs the OS updates Pollen's fleet server sends it,
/// and which early ring of those rollouts it joins ([`OsSetParams`]). [`OsStatus::auto_updates`]
/// and [`OsStatus::ring`] read them back. New route: an `updaterd` predating it answers
/// METHOD_NOT_FOUND, and an image whose `microduck-osupdate` predates the switch answers
/// [`code::NOT_SUPPORTED`] — both fields are then absent from `os.status`, which a client reads
/// as "this robot has no switch", not as off.
///
/// # v74 — walk or roller from the phone
///
/// `btd` now routes [`method::ROBOT_SET_MODE`], so the app's home screen can switch the drive mode
/// over Bluetooth the way the `roller_skating_mode` tag already does. A route
/// opening, not a wire change, as v67 was: an older `btd` refuses it with PERMISSION_DENIED, by
/// name, which is how the app tells — the robot then needs this release for the switch to work.
/// WebRTC still refuses it.
///
/// # v75 — `nfc.hold`
///
/// [`method::NFC_HOLD`]: `nfcd` acts on none of the tags touched, for a while, so an
/// app setting up a stack of cards does not switch the mode or start a pairing with each one it
/// handles ([`NfcHoldParams`], answered with an [`IntentResult`]). `nfc.read` and `nfc.write` work
/// as ever meanwhile. New route on `nfcd` and on `btd`: an older `nfcd` answers METHOD_NOT_FOUND,
/// an older `btd` PERMISSION_DENIED, both by name — the robot then needs this release, and the
/// cards it is shown act as they always did.
///
/// # v76 — chorale pieces from the Hub
///
/// [`method::CHORALE_DOWNLOAD`] fetches a MIDI score from a Hugging Face dataset, checks that a
/// duck can sing it, and stores it where `robotd` finds it; [`method::CHORALE_REMOVE`] takes one
/// away. Both served by `updaterd`, the daemon with a network stack: an older one answers
/// METHOD_NOT_FOUND. A downloaded piece's beacon id is 128 and up, from a hash of the file
/// (`sounds::chorale::library`), and its beacon carries sixteen more bits of that hash after the
/// roster ([`ChoraleBeacon::piece_check`]). Every other beacon is the layout before, byte for
/// byte. A duck on v75 or older reads a downloaded piece's beacon as somebody else's
/// advertisement and keeps listening; it could not have sung the piece anyway.
///
/// [`method::ROBOT_CHORALE_PIECES`], on `robotd`: every piece this robot can sing, built in and
/// downloaded, with the id `--piece` takes. An older `robotd` answers METHOD_NOT_FOUND.
///
/// # v77 — a skill's twist, given when it is asked for
///
/// [`DoParams::command`]: the twist a configured skill is fed for this one run, in place of the
/// constant in its `[[policy.skill]]` entry — how a policy whose command is *where* (an object on
/// the floor, say) is aimed without re-adding the skill for each place. Absent is the stored
/// constant, and is not serialised, so an older client asks what it always asked and a v77 client
/// that names no twist is understood by an older `robotd`. A v77 client naming one to an older
/// `robotd` is refused for the unknown field, by name — the robot then needs this release.
///
/// A twist is taken only inside the range the skill's config entry declares, and a skill that
/// declares none takes none: see [`DoParams::command`]. The range is the robot's config and is
/// not on the wire.
///
/// # v78 — footsteps: `robot.footstepGoal`, `robot.footsteps`, `robot.footstepStop`
///
/// [`method::ROBOT_FOOTSTEP_GOAL`]: walk to a pose on planned footsteps, FootstepNet replanning at
/// every touchdown. [`method::ROBOT_FOOTSTEPS`]: walk a scripted pattern of landings.
/// [`method::ROBOT_FOOTSTEP_STOP`]: give either up, at once. All three are new routes
/// on `robotd`: an older one answers METHOD_NOT_FOUND, by name, and needs this release.
/// [`RobotState::footsteps`] ([`FootstepsState`]) is what the walk is doing — the soles, the swing
/// target, the plan, the goal and the recent landings — present only while one runs and for a
/// moment after; an older client ignores it, an older robot never sends it.
///
/// # v79 — where the object on the floor is
///
/// [`method::ROBOT_OBJECT`] asks `robotd` to estimate where the small object the `object` detector
/// boxes is on the floor, for as long as somebody keeps asking; [`RobotState::object`] carries the
/// estimate — [`ObjectState`] — while it runs, and is absent otherwise, so an older client reads
/// the frame it always did. An older `robotd` answers METHOD_NOT_FOUND. Underneath it is one more
/// `media.detect` subscription, for the `object` detector, so it needs nothing new of `mediad`.
///
/// # v80 — fetch: find the object, walk to it, pick it up
///
/// [`method::ROBOT_FETCH`] starts (or, with `stop`, ends) the behaviour that strings the three
/// together: the object estimate (v79), a walk on footsteps (v78) and the grasp skill aimed by
/// `robot.do`'s `command` (v77). [`RobotState::fetch`] ([`FetchState`]) is what it is doing — the
/// phase, the try, why the last one failed, the footstep goal and the position the grasp was
/// given — while it runs and for a few seconds after. An older `robotd` answers
/// METHOD_NOT_FOUND; an older client never sees the block. [`ObjectState::in_range`] now follows
/// the range the fetch's grasp skill declares, when it declares one.
///
/// # v81 — the fetch approaches on the walking policy
///
/// [`FetchState`] gains `gait`, `twist`, `path`, `lookahead`, `soles`, `drive_s` and `drive_m`:
/// the long approach is now walked by the walking policy on a twist read off the footstep plan,
/// and only the last placing is a footstep goal. No method changed; an older client ignores the
/// new fields.
///
/// # v82 — the camera, for drawing the floor into its picture
///
/// [`RobotState::camera_view`] ([`CameraView`]): where the head camera is and how it projects,
/// while a footstep walk or a fetch has something on the floor worth drawing — so a client can
/// put the planned footsteps into the video. Additive; an older client ignores it.
///
/// # v83 — which way a long object lies
///
/// [`SeenObject::axis_rays`]: the ends of the long and short axes of the thing in an `object`
/// box, from its pixels. [`ObjectState::angle`], `axis_odom`, `elongation` and `extent_m`: that
/// shape on the floor, smoothed. [`FetchState::object_shape`], `command_angle`, `keep_out` and
/// `via`: what the fetch does with it — stands so that a long object lies across the beak, tells
/// a grasp skill that takes one the angle, and keeps its feet off the object. Additive.
///
/// # v84 — the two branches meet
///
/// The object grasp branch and `autod-v2` both numbered on from v77. The grasp's v78 to v83 keep
/// their numbers above; what `autod-v2` had is here, until the grasp goes to `main` and is
/// renumbered after it.
///
/// `main`'s v78, the duck's looks, kept on the robot: [`method::SYSTEM_SET_LOOKS`] stores the shell
/// colour and sticker pattern its owner picked in the app, and [`SystemInfoResult::looks`] says
/// them back, so a second phone draws the same duck and `vetbook.share` can put them in the
/// published book ([`Looks`]). An older `configd` answers METHOD_NOT_FOUND, an older `btd`
/// PERMISSION_DENIED, both by name.
///
/// `autod-v2`'s v79, what moved in the picture: [`method::MEDIA_MOTION`], a local subscription like
/// [`method::MEDIA_DETECT`], for change rather than things — one [`MotionSeen`] per look, each
/// region carrying the camera ray of its centre. Its client is `autod`'s attention. An older
/// `mediad` refuses the method, and `autod` says once that the duck will not notice motion.
///
/// # v85 — a voice with the beak full
///
/// [`SoundParams::muffled`]: the same sound, as it comes out round something held in the beak. An
/// older `robotd` refuses it by name. Sent only when it is wanted, so nothing else changes.
///
/// # v86 — how dark it is
///
/// [`MotionSeen::camera_ms`], for `autod`'s flashlight. An older `mediad` leaves it out, and the duck
/// does not light its way.
///
/// # v87 — a configured skill that would not load
///
/// `main`'s v79, renumbered after the branches met (see v84): [`SkillParams::error`], why a
/// `[[policy.skill]]` entry was left out of what the robot is running. Such an entry used to take
/// every policy down with it; now it costs its own skill, and this is where `robot.skills` says so.
/// Absent when the skill is fine. A client from before it, reading a robot with such an entry,
/// refuses the unknown field, and needs this release to list that robot's skills.
///
/// # v88 — somebody has the robot to themselves
///
/// [`method::ROBOT_RESERVE`], a lease `nfcd` takes for the photo sequence, and
/// [`RobotState::reserved`], which `autod` reads to stand aside. An older `robotd` refuses the method
/// by name: the photo is taken all the same, with the duck on its own moving through it as before.
///
/// # v89 — the colour of the object on the floor
///
/// [`SeenObject::colour`] and [`ObjectState::colour`]: a word for the thing's own colour, from the
/// pixels its shape is read from, for the duck's likes and dislikes. Additive; an older `mediad`
/// leaves it out, and the duck then has no favourite to see.
///
/// # v90 — the duck takes its own photos
///
/// [`method::PHOTO_SNAP`]: a picture as the camera sees it now, without the photo tag's pose and
/// countdown, kept in the gallery and marked [`Photo::by`] `duck`. The duck on its own asks for one
/// now and then. Local only; an older `nfcd` refuses the method by name and the duck takes none.
///
/// # v91 — ducks that know each other are around
///
/// `[social] presence`: a duck puts an idle beacon on the air and listens without singing
/// ([`ChoraleBeacon::present_only`]), on by default while it is on its own. [`RobotState::ducks`]
/// lists the ducks heard, with [`ChoraleHeard::rssi`] for how near. Additive; an older `btd` sends
/// no strength and an older `robotd` no list.
///
/// # v92 — ducks sing together on their own
///
/// [`DuckAround::willing`]: a duck around that would sing — in a chorale, or waiting for one —
/// rather than only present. `[social] sing` lets the duck's own brain start or join a chorale
/// with `robot.chorale` while it is on its own. Additive; an older `robotd` never says willing, and
/// the duck then never joins one.
///
/// # v93 — hands
///
/// `media.detect` knows a `hand` detector: a palm detector and 21 landmarks per hand, run on the
/// NPU beside a person. Its boxes carry [`SeenObject::hand`] — the pose the fingers make and every
/// landmark as a ray — and their `ray` is the palm's middle. Additive; an older `mediad` names
/// `hand` in [`ObjectsSeen::missing`] and an older `autod` never asks for it.
///
/// # v94 — the circle
///
/// [`SeenHand::pose`] can be `circle`: thumb and index in a ring, the other fingers out. It used to
/// be `other` or `open`. Additive; an older `autod` reads it as `other`, and an older `mediad` never
/// says it, so the duck is never fooled by one.
///
/// # v95 — the finger gun, and playing dead
///
/// [`SeenHand::pose`] can be `gun` and `bang`: index and middle aimed down at the duck with the rest
/// folded, thumb up, then thumb dropped. They used to be `other`. `robot.do` answers to
/// `play_dead`: over backwards on purpose, seven seconds on its back, up again by itself; the
/// driving label is `play_dead` meanwhile, and `robot.head` and `robot.mouth` still move the head
/// and the beak. Additive: an older `robotd` refuses the name, and the duck sits down to die
/// instead.
pub const API_VERSION: u32 = 95;

/// The observation width of the original policy family, which leaves the mouth out.
///
/// Here rather than only in `duck_control` because it is a **contract with whoever publishes a
/// policy**, not an implementation detail: it is what a repo's manifest declares, what
/// `updaterd` refuses a mismatched policy on before downloading it, and what `robotd` refuses it
/// on at load. `duck_control::obs` is still where the observation is built, and a test there
/// asserts the two agree. [`POLICY_SHAPES`] is the full list a robot accepts.
pub const POLICY_OBS_LEN: usize = 61;

/// The action count, on the same footing as [`POLICY_OBS_LEN`]: fifteen servos, fourteen of them
/// driven by a policy of the original family.
pub const POLICY_ACTION_LEN: usize = 14;

/// The observation width of the family that drives the mouth (2026-12): the joint blocks are 15
/// wide, and a mouth command follows the 13-wide command block.
pub const POLICY_MOUTH_OBS_LEN: usize = 65;

/// The action count of that family: every servo, the mouth included.
pub const POLICY_MOUTH_ACTION_LEN: usize = 15;

/// Every `(obs_len, action_len)` a robot runs. The two go together: a 65-wide observation with 14
/// actions is no family, and is refused like any other wrong shape. `robotd` tells the families
/// apart by the network's own shape, so a robot can run one of each at once.
pub const POLICY_SHAPES: [(usize, usize); 2] = [
    (POLICY_OBS_LEN, POLICY_ACTION_LEN),
    (POLICY_MOUTH_OBS_LEN, POLICY_MOUTH_ACTION_LEN),
];

/// The robot this daemon drives, as a policy manifest spells it. Refusing a policy published for
/// something else is cheaper than discovering it in the way the robot moves.
pub const ROBOT_MODEL: &str = "microduck";

/// The longest an update may legitimately go quiet, in seconds — the pre-install hook's ceiling.
///
/// **Here rather than in `updater`, because it is a contract with every client.** The phase
/// notification for a hook arrives *before* the hook runs, so a client watching an apply sees
/// nothing at all while the hook works — and that hook installs what a release needs and the board
/// may not have: ONNX Runtime, and around 100 MB of apt for `mediad`'s GStreamer stack on a board
/// that has never had it. A client whose idle budget is shorter than this reports a working update
/// as a robot that stopped answering, which is exactly what `duckctl` did the first time this
/// ceiling moved.
///
/// `updaterd` enforces it and every client sizes its own budget above it. Both read this constant,
/// so the two cannot disagree.
pub const UPDATE_MAX_SILENCE_SECONDS: u64 = 600;

pub const DEFAULT_SOCKET: &str = "/run/updaterd.sock";

/// The file in `updaterd`'s `state_dir` whose presence makes this robot a dev board: it trusts
/// the team dev key `updaterd` carries built in, so `robotctl update apply --ref <branch>`
/// installs what CI built for that branch.
///
/// `robotctl configure --allow-dev-daemon on|off` writes and removes it; `updaterd` reads it at
/// startup. A file in `state_dir` rather than a key in `updater.toml` because `/etc` is the
/// image's on an A/B robot and an OS update replaces it, while `state_dir` is under
/// `/var/lib/robot`, which survives. `docs/design/updater-design.md` §5.4 owns the mechanism.
pub const DEV_BUILDS_MARKER: &str = "allow-dev-builds";

pub mod led;
pub mod vetbook;

/// Where each service listens by default.
///
/// These are defaults matching the shipped units, not a contract the daemons are bound by —
/// every one takes a `--socket` override, and `updaterd` reads `robot_socket` from its config.
/// They live here because more than one client needs them: `robotctl` and `btd` both connect
/// to all three, and a path duplicated per client is a path that drifts per client.
pub mod socket {
    /// `updaterd`. Same value as [`super::DEFAULT_SOCKET`], which predates this module.
    pub const UPDATER: &str = super::DEFAULT_SOCKET;
    pub const ROBOT: &str = "/run/robotd.sock";
    pub const CONFIG: &str = "/run/configd.sock";
    /// `padd`'s raw input tap — [`super::method::PAD_INPUT`], and nothing else.
    ///
    /// Under `/run/padd/` because that is `padd`'s `RuntimeDirectory=`, which is the only place a
    /// process running under `ProtectSystem=strict` may create a file. systemd removes the
    /// directory when the unit stops, so a socket left behind cannot outlive the daemon that
    /// would have answered on it.
    pub const PAD: &str = "/run/padd/pad.sock";

    /// `tofd`'s depth stream — [`super::method::TOF_STREAM`], and nothing else.
    /// Under `/run/tofd/` for the same reason as the pad's: it is that unit's
    /// `RuntimeDirectory=`, so systemd removes the socket when the daemon stops.
    pub const TOF: &str = "/run/tofd/tof.sock";

    /// `mapd`'s map and pose — every [`super::method`] in the `map.*` namespace. Under `/run/mapd/`
    /// for the same reason as the depth stream's.
    pub const MAP: &str = "/run/mapd/map.sock";

    /// `mediad`'s on-demand raw-frame endpoint. It is local-only: a raw camera frame is for a
    /// recorder or perception process on the robot, not a multi-megabyte WebRTC control reply.
    pub const MEDIA: &str = "/run/mediad/media.sock";

    /// `nfcd`'s — [`super::method::NFC_WRITE`] and [`super::method::NFC_READ`], and the photos it
    /// takes: [`super::method::PHOTO_LIST`], [`super::method::PHOTO_GET`],
    /// [`super::method::PHOTO_DELETE`]. Under `/run/nfcd/`, its
    /// `RuntimeDirectory=`, for the same reason as the pad's.
    pub const NFC: &str = "/run/nfcd/nfc.sock";

    /// `btd`'s wifi lane: a `btd` session — Bluetooth's routing table, word for word — for a phone
    /// on the robot's network. Not for clients on the robot: `duck-gateway` is the only one, and
    /// it connects only after the phone has proved the setup code. Under `/run/btd/`, `btd`'s
    /// `RuntimeDirectory=`, mode 0600, owned by `btd`, which `duck-gateway` also runs as.
    pub const BTD_LANE: &str = "/run/btd/lane.sock";
}

/// Where each daemon publishes what it is running: `/run/<service>/identity.json`.
///
/// One directory per service rather than one shared directory, because that is what
/// `RuntimeDirectory=<service>` in a unit file gives — and it has to be that, for two reasons no
/// tidier layout survives. `btd` and `padd` run under `ProtectSystem=strict`, so the filesystem is
/// read-only to them *except* what systemd grants, and `RuntimeDirectory` is the grant. And systemd
/// deletes the directory when the unit stops, so a stopped daemon cannot leave a stale identity
/// behind claiming to be running.
pub fn identity_path(service: &str) -> std::path::PathBuf {
    runtime_root().join(service).join("identity.json")
}

/// Where the per-service runtime directories live: `/run`, unless `DUCK_RUNTIME_DIR` says otherwise.
///
/// Not a configuration knob for a robot — nothing on the board sets it. It exists so this is testable
/// at all, since a test cannot write to `/run`, and it is the same reason a daemon run by hand on a
/// laptop can publish an identity: `/run` is root-owned there too, and on macOS it does not exist.
pub fn runtime_root() -> std::path::PathBuf {
    std::env::var_os("DUCK_RUNTIME_DIR")
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|| std::path::PathBuf::from("/run"))
}

/// The robot's joint order, as every positional vector on the wire is indexed.
///
/// It lives here rather than in `duck_control::model` because it *is* protocol:
/// [`RobotState::joints`] and [`RobotState::targets`] are bare arrays of numbers, and a
/// client that cannot name index 3 cannot display them. `duck-control` re-exports this
/// table, so the wire order and the order the servos are driven in are one list, not two
/// that must be kept in step.
///
/// Left leg (5) · neck/head/mouth (5) · right leg (5).
pub const JOINT_NAMES: [&str; 15] = [
    "left_hip_yaw",
    "left_hip_roll",
    "left_hip_pitch",
    "left_knee",
    "left_ankle",
    "neck_pitch",
    "head_pitch",
    "head_yaw",
    "head_roll",
    "mouth",
    "right_hip_yaw",
    "right_hip_roll",
    "right_hip_pitch",
    "right_knee",
    "right_ankle",
];

/// Each joint's Dynamixel ID, indexed as [`JOINT_NAMES`].
///
/// Protocol for the same reason the names are: [`BusHealth::missing`] carries IDs, because the ID
/// is what is printed on the servo a person has to go and find, and a client has to be able to
/// say which joint that is. `duck-control` re-exports it, so the IDs the bus is driven with and
/// the ones a client names are one table.
pub const JOINT_IDS: [u8; 15] = [
    20, 21, 22, 23, 24, // left leg
    30, 31, 32, 33, 34, // neck, head, mouth
    10, 11, 12, 13, 14, // right leg
];

/// The joint a Dynamixel ID drives, if it is one of [`JOINT_IDS`].
pub fn joint_of(id: u8) -> Option<&'static str> {
    JOINT_IDS
        .iter()
        .position(|&known| known == id)
        .map(|index| JOINT_NAMES[index])
}

/// Method names, as they go on the wire. Namespaced so a new namespace cannot collide
/// with `update.*`. [`Call`] is the typed form.
pub mod method {
    pub const HELLO: &str = "hello";

    /// One raw camera frame. `mediad` answers the JSON-RPC header, followed immediately by the
    /// bytes named in that header, on its local Unix socket.
    /// Deliberately not a `Call`: its binary tail must never enter Service/Lane routing
    /// or the WebRTC control datachannel. Local clients dial `socket::MEDIA` explicitly.
    pub const MEDIA_FRAME: &str = "media.frame";

    /// Look for a laser dot in the camera frames, on `mediad`'s local socket. Answered with
    /// `null`, then a stream of [`MEDIA_LASER_DOT`] notifications for as long as the connection
    /// stays open — closing it is how a subscriber stops the detector.
    ///
    /// Local-only, like [`MEDIA_FRAME`], and not a `Call`: its only client is `robotd`, which
    /// turns a direction into a place on the floor. Params are [`super::LaserDetectParams`].
    pub const MEDIA_LASER: &str = "media.laser";
    /// `mediad` → subscriber: one look's answer, [`super::LaserDot`]. Sent whether or not a dot
    /// was found, because "nothing" is what lets a tracker let go.
    pub const MEDIA_LASER_DOT: &str = "media.laserDot";

    /// Look for the purple ball in the camera frames, on `mediad`'s local socket — the laser's
    /// subscription, for a ball: answered with `null`, then one [`MEDIA_BALL_SEEN`] per look until
    /// the connection closes. Local-only and not a `Call`; its client is `robotd`'s autonomous
    /// soccer. Params are [`super::BallDetectParams`].
    pub const MEDIA_BALL: &str = "media.ball";
    /// `mediad` → subscriber: one look's answer, [`super::BallSeen`], sent whether or not a ball
    /// was found.
    pub const MEDIA_BALL_SEEN: &str = "media.ballSeen";

    /// Run neural detectors on the camera frames, on `mediad`'s local socket — the laser's
    /// subscription, for boxes: answered with `null`, then one [`MEDIA_DETECTED`] per look until
    /// the connection closes. Local-only and not a `Call`; its clients are `robotd`'s follower
    /// and `autod`'s attention.
    /// Params are [`super::DetectParams`]. (v71)
    pub const MEDIA_DETECT: &str = "media.detect";
    /// `mediad` → subscriber: one look's answer, [`super::ObjectsSeen`], sent whether or not
    /// anything was found.
    pub const MEDIA_DETECTED: &str = "media.detected";

    /// Look for what moved between one look and the next, on `mediad`'s local socket: answered
    /// with `null`, then one [`MEDIA_MOVED`] per look until the connection closes. Local-only and
    /// not a `Call`; its client is `autod`'s attention. Params are [`super::MotionDetectParams`].
    /// (v79)
    pub const MEDIA_MOTION: &str = "media.motion";
    /// `mediad` → subscriber: one look's answer, [`super::MotionSeen`], sent whether or not
    /// anything moved.
    pub const MEDIA_MOVED: &str = "media.moved";

    pub const CHECK: &str = "update.check";
    pub const APPLY: &str = "update.apply";
    pub const ROLLBACK: &str = "update.rollback";
    pub const RESET_TO_GOLDEN: &str = "update.resetToGolden";
    pub const SELECT: &str = "update.select";
    pub const PIN: &str = "update.pin";
    pub const STATUS: &str = "update.status";
    pub const LIST_INSTALLED: &str = "update.listInstalled";
    pub const LOG: &str = "update.log";
    pub const SHOW: &str = "update.show";
    pub const SUBSCRIBE: &str = "update.subscribe";

    /// Server → client notification. Never carries an `id`.
    pub const PROGRESS: &str = "update.progress";

    // ── robotd's side ────────────────────────────────────────────────────────
    //
    // `updaterd` calls these. Every one must be answerable while the robot is in a bad
    // state — that is the whole point of asking.

    /// May the control loop be restarted right now?
    pub const ROBOT_SAFE_TO_RESTART: &str = "robot.safeToRestart";
    /// Did the robot come up correctly? The post-update health gate.
    pub const ROBOT_HEALTH: &str = "robot.health";
    /// Which model API version does this build implement?
    pub const ROBOT_MODEL_API: &str = "robot.modelApi";

    // ── intents ──────────────────────────────────────────────────────────────
    //
    // What a client asks the robot to *do*, as opposed to what `updaterd` asks it about.
    // Clients send intents, never joint commands: `robotd` stays authoritative on what is
    // executable (`architecture.md` §6).
    //
    // Two kinds, and JSON-RPC's two message families map onto them exactly:
    //
    //   * **Continuous** — `move`, `head`. Sent as *notifications* (no `id`, no reply),
    //     20–50 Hz, last-writer-wins, expiring. No response traffic at rate, and when they
    //     later travel over WebRTC they belong on the unreliable channel, because a
    //     retransmitted 80 ms-old stick position is worse than useless (`architecture.md`
    //     §5.2). The message family already says which channel it wants.
    //   * **Discrete** — `stop`, `enable`. Sent as *requests*, answered, because the caller
    //     needs to know whether it was accepted and why not.

    /// Velocity twist. Continuous; send as a notification.
    pub const ROBOT_MOVE: &str = "robot.move";
    /// Head joint targets. Continuous; send as a notification.
    pub const ROBOT_HEAD: &str = "robot.head";
    /// Point the camera at a trunk-frame point; the daemon runs the gaze IK.
    /// Discrete; send as a request — the answer says what the head will do.
    pub const ROBOT_LOOK: &str = "robot.look";
    /// Stop moving — zero the velocity. Not "go limp".
    pub const ROBOT_STOP: &str = "robot.stop";
    /// Turn policy execution on or off.
    pub const ROBOT_ENABLE: &str = "robot.enable";

    // ── power to the joints ──────────────────────────────────────────────────
    //
    // The pair, and they are a pair: nothing else in this API turns the motors on or off.
    // `robot.enable` is about the *policy* — it can bring a limp robot up as a side effect of
    // being asked to drive, but "stand up" and "let go" are their own decisions and deserve
    // their own names.
    //
    // Both belong to `robotd` rather than to a subcommand, which is the point of adding them:
    // `robotd init` opens the motor bus itself, so it needs the daemon stopped, and two writers
    // on one UART corrupt each other's replies. The daemon owns the bus; ask the daemon.

    /// Power the joints and ramp to the home pose.
    ///
    /// Unlike [`ROBOT_ENABLE`] this needs no policy: "stand up" is a reasonable thing to ask of a
    /// robot with no walking network at all, and it is what a bench robot needs before anything
    /// else can be tested.
    pub const ROBOT_INIT: &str = "robot.init";

    /// Cut power to the joints. **The robot will collapse** if nothing is holding it.
    ///
    /// Named `relax` rather than `limp` because `gain_limp` already means something else — the soft
    /// yield a fallen robot is commanded at, which keeps torque on. This is the register.
    pub const ROBOT_RELAX: &str = "robot.relax";

    /// Reboot servos: the REBOOT instruction, which clears a latched hardware error (overload,
    /// overheating, electrical shock) that otherwise holds torque off until the battery is pulled.
    /// Torque is cut on every joint first and the robot is back at limp afterwards, so `robot.init`
    /// or `robot.enable` brings it up from a known state. Discrete; send as a request.
    pub const ROBOT_REBOOT_MOTORS: &str = "robot.rebootMotors";

    /// Put the robot down for a rest: [`ROBOT_SHUTDOWN`]'s sequence without the power-off. A
    /// driving robot sits with the sitstand policy, eases into the rest pose, then has torque cut
    /// and every servo rebooted ([`ROBOT_REBOOT_MOTORS`]); a robot that cannot sit is rebooted
    /// where it is. Ends limp, ready for `robot.init`. Discrete; send as a request.
    pub const ROBOT_REST: &str = "robot.rest";

    // ── skills ───────────────────────────────────────────────────────────────
    //
    // One-shot scripted moves, ported from `microduck_runtime`. Each swaps a dedicated
    // policy in for a fixed window (or, for sit, until toggled back); the observation
    // layout is the same 61-D vector throughout, so a skill is a session choice plus a
    // command-block encoding, not a new contract.

    /// Run a one-shot skill, or toggle sit↔stand. Answered — a refusal names the
    /// scripted move already holding the robot.
    pub const ROBOT_DO: &str = "robot.do";
    /// Standing body pose: z / roll / pitch offsets. Continuous; send as a notification.
    ///
    /// `active: false` snaps the pose back to nominal — that is the prototype's B-button
    /// exit, which zeroes instantly rather than gliding.
    pub const ROBOT_POSE: &str = "robot.pose";
    /// Mouth opening, 0 (closed) to 1 (open). Continuous; send as a notification. Under a
    /// policy of the original family the robot moves the mouth to it directly; under one that
    /// drives the mouth it is that policy's mouth command (`docs/design/robotd-design.md` §2.2).
    pub const ROBOT_MOUTH: &str = "robot.mouth";
    /// Walk to a pose ([`FootstepGoalParams`]) on planned footsteps: FootstepNet replans at every
    /// touchdown and the footstep policy places each foot; the other foot squares up at the end
    /// and the gait takes the robot back. Refused, with a reason, unless the policy is driving
    /// and `[policy] footstep_control` has both networks loaded. A twist from any driver, a
    /// skill, a sit, body-pose mode or [`ROBOT_FOOTSTEP_STOP`] ends it. (v78)
    pub const ROBOT_FOOTSTEP_GOAL: &str = "robot.footstepGoal";
    /// Walk a scripted footstep pattern ([`FootstepsParams`]) with the footstep policy, anchored
    /// where the robot stands — for checking placement against marks on the floor. Same refusals
    /// and the same ways out as [`ROBOT_FOOTSTEP_GOAL`]. (v78)
    pub const ROBOT_FOOTSTEPS: &str = "robot.footsteps";
    /// Give up the goal or pattern being walked, now: the gait has the robot on the next tick,
    /// whatever the feet are doing — a walk that needs stopping may be one whose next touchdown
    /// never comes. Accepted with nothing running: there is then nothing to stop. (v78)
    pub const ROBOT_FOOTSTEP_STOP: &str = "robot.footstepStop";
    /// Play one of the robot's voice-bank sounds — chirp, greet, coo... `wheee` is the
    /// held ride: `hold: true` starts it and must keep arriving (a notification per tick,
    /// like the mouth) or the ride ends; `hold: false` releases it deliberately. The two
    /// endings differ: a deliberate release cuts the ride, a hold that stops arriving plays
    /// it out through its end segment.
    ///
    /// Refused, with a reason, by a robot that has no voice — audio disabled, or no bank
    /// rendered. Sounds are never refused for circumstance (a chirp out of a fallen robot
    /// is diagnostics, not danger), but "accepted" from a robot that cannot make a sound
    /// would make `robotctl quack` lie about which duck answered.
    pub const ROBOT_SOUND: &str = "robot.sound";
    /// Switch the flashlight — the face's RGB LED — on, off, or over, in a colour. Discrete; send
    /// as a request. Refused, with a reason, by a board without one (the Zero 3W, the simulator).
    pub const ROBOT_FLASHLIGHT: &str = "robot.flashlight";
    /// Pick the ToF theremin up, or put it down: the head's depth sensor becomes an
    /// instrument, and the distance of a hand in front of the beak is the pitch — and the
    /// mouth opening, which rises with it, so the note is visible as well as audible.
    ///
    /// Discrete; send as a request, and idempotent both ways. The answer says whether the
    /// robot took the instrument — it has a voice, and depth frames are arriving. From then
    /// on the nearest return inside the playable band is the hand: an explicit mode with
    /// nothing clever inside it, because the clever version could not be relied on to mean
    /// the same thing twice on real frames.
    ///
    /// [`ROBOT_STATE`]'s `theremin` block carries the live pitch, the mouth, and a line of
    /// what the sensor said about the frame — which is the field diagnostic for this whole
    /// feature.
    pub const ROBOT_THEREMIN: &str = "robot.theremin";
    /// Switch laser tracking on or off: a laser dot on the floor in front of the camera is
    /// followed with the head and walked to. Discrete; send as a request, idempotent both ways.
    ///
    /// It shares the robot with every other driver rather than taking it: a client stick that is
    /// deflected wins over the dot, and with no dot in sight the robot does what it was asked
    /// to. [`ROBOT_STATE`]'s `laser` block carries what the camera sees — including the colour
    /// of the reddest bright pixel when nothing passed the thresholds, which is what tuning
    /// `[laser]` needs.
    pub const ROBOT_LASER_TRACK: &str = "robot.laserTrack";
    /// Ask for the position of the small object on the floor, for the next few seconds: `robotd`
    /// subscribes to the `object` detector while somebody keeps asking and lets go when nobody
    /// does. The estimate is [`ROBOT_STATE`]'s `object` block. See [`ObjectAskParams`]. (v79)
    pub const ROBOT_OBJECT: &str = "robot.object";
    /// Have the robot to yourself for a while: what it is playing at ends — an emotion, a fetch, the
    /// laser, a ball game it plays by itself — and the duck on its own stands aside until the lease is
    /// given back or runs out. It refuses nobody's commands. See [`ReserveParams`]. (v88)
    pub const ROBOT_RESERVE: &str = "robot.reserve";
    /// Fetch: find the small object on the floor, walk to it on footsteps, place the feet, pick
    /// it up with the grasp skill and check the beak holds it — or, with `stop`, end that now.
    /// Refused at the door, with the reason, when something it needs is missing: the policy not
    /// driving, no footstep networks, no grasp skill or one that declares no command range, no
    /// `object` detector model. What it is doing is [`ROBOT_STATE`]'s `fetch` block. See
    /// [`FetchParams`]. (v80)
    pub const ROBOT_FETCH: &str = "robot.fetch";
    /// Write a text onto the next tag touched to the reader: one NDEF text record, as a phone
    /// app writes it, so the tag then reads as that text everywhere — a mode tag, a pairing tag.
    /// The answer comes when a tag has been written and read back, or when none was touched in
    /// time; see [`super::NfcWriteResult`]. Answered by `nfcd`.
    ///
    /// An NTAG (NFC Forum Type 2) is written, and on the beta board's reader an ISO 15693 tag
    /// (Type 5) too, formatted first if blank. A MIFARE Classic, a locked tag or a text too long
    /// for the tag is refused with why, and nothing on it changes.
    pub const NFC_WRITE: &str = "nfc.write";
    /// Read the next tag touched to the reader, or one already lying on it, and say what it
    /// holds: its UID and its NDEF text and URI records. The answer comes when a tag has been
    /// read or when none was touched in time; see [`super::NfcReadResult`]. Answered by `nfcd`.
    ///
    /// While a read waits, the tag touched is read rather than acted on: reading a pairing tag
    /// does not pair, reading a mode tag does not switch the mode.
    pub const NFC_READ: &str = "nfc.read";
    /// Stop acting on tags for a while, or start again; see [`super::NfcHoldParams`]. Answered by
    /// `nfcd` with an [`super::IntentResult`].
    ///
    /// While held, a tag touched starts nothing — no mode, no pairing, no photo —
    /// and one still on the reader when the hold ends starts nothing either until it is lifted.
    /// `nfc.read` and `nfc.write` are served as ever. The hold ends on its own after its time-to-
    /// live, so an app that went away does not leave the robot's cards dead.
    pub const NFC_HOLD: &str = "nfc.hold";
    /// The photos the photo sequence has kept, newest first: a name, a size and when each was
    /// taken; see [`super::PhotoListResult`]. Answered by `nfcd`, from its photo directory, while
    /// a sequence runs too. No params.
    pub const PHOTO_LIST: &str = "photo.list";
    /// A chunk of one photo, base64, at an offset: the picture as kept, or with `preview` a small
    /// JPEG of it made on first asking. At most [`super::PhotoGetParams::MAX_LEN`] bytes a call, so
    /// a reply fits a BLE line; see [`super::PhotoChunk`]. Answered by `nfcd`.
    pub const PHOTO_GET: &str = "photo.get";
    /// Delete one photo, and its preview. Answered by `nfcd`; see [`super::PhotoDeleteResult`].
    pub const PHOTO_DELETE: &str = "photo.delete";
    /// Take a photo: the photo tag's pose, flashlight countdown and picture, without the e-ink
    /// display — the head back to the centre after, the robot left standing or seated as it was.
    /// No params; the answer is [`super::IntentResult`], given once the sequence has started, not
    /// once the picture is kept: the picture shows up in [`PHOTO_LIST`] about seven seconds later.
    ///
    /// Refused while a photo is being taken (asked, or a tag's), when `robotd` cannot be asked,
    /// and when the robot is busy with something it would be wrong to interrupt — a skill, a
    /// ground pick, a rest — the tag's own rule. A robot that is not driving is started first,
    /// as for the tag. Answered by `nfcd`, which takes them. (v68)
    pub const PHOTO_TAKE: &str = "photo.take";
    /// A picture as the camera sees it now, kept with the others and marked as the duck's own
    /// ([`super::Photo::by`]): no quack, no pose, no countdown, no flash. For the duck on its own,
    /// which takes one now and then of what caught its eye. Answered by `nfcd` once the picture is
    /// asked for, not once it is kept; refused while a photo sequence runs. Local only: a picture
    /// nobody is warned of is not one a phone may ask for. (v90)
    pub const PHOTO_SNAP: &str = "photo.snap";
    /// Soccer mode, and autonomous soccer on top of it. Discrete; send as a request, idempotent;
    /// the answer is [`super::IntentResult`]. Params are [`super::SoccerParams`].
    ///
    /// Soccer mode itself moves nothing: it is what a pad daemon reads (in [`ROBOT_MODE`]'s
    /// answer) to put the kicks on the bumpers and autonomous soccer on D-pad down. Autonomous
    /// soccer finds the purple ball with the camera, walks to it and kicks it with the nearer
    /// foot, then looks for it again — sharing the robot the way laser tracking does: a deflected
    /// client stick wins. Switching soccer on switches laser tracking off, and the other way round.
    pub const ROBOT_SOCCER: &str = "robot.soccer";
    /// The duck on its own (`autod`), on or off. Discrete; send as a request, idempotent; the
    /// answer is [`super::IntentResult`]. Params are [`super::AutonomyParams`].
    ///
    /// A switch `robotd` holds and `autod` obeys, read back in [`ROBOT_MODE`]'s answer and in
    /// [`ROBOT_STATE`]'s `autonomous`. It starts at boot from `[autonomous] enabled`; this changes
    /// it until the next boot. An NFC `autonomous_mode` tag sends it, and every other mode tag
    /// switches it off. `docs/design/autonomous.md` owns what the duck then does.
    pub const ROBOT_AUTONOMOUS: &str = "robot.autonomous";
    /// Start or stop looking for other ducks to sing with. Discrete; the answer is
    /// [`super::ChoraleResult`].
    ///
    /// What it starts is *listening*, not singing: the robot begins broadcasting a beacon saying
    /// it is willing, and watching for others. Two willing ducks in radio range then start a piece
    /// between themselves with nobody in charge — the lower id conducts — and a third joins what it
    /// finds already under way.
    ///
    /// Refused outright by a robot whose config has not opted in (`[chorale] accept`), which is
    /// false by default: a chorale moves the mouth and the head, and a robot that began animating
    /// because another robot walked into the room would be doing unrequested motion.
    pub const ROBOT_CHORALE: &str = "robot.chorale";
    /// Every piece this robot can sing — built in, then downloaded (`chorale.download`) — with
    /// the id [`super::ChoraleParams::piece`] takes. No params; answer
    /// [`super::ChoralePieces`]. Re-reads the library first, so a download a moment ago is in it.
    pub const ROBOT_CHORALE_PIECES: &str = "robot.chorale_pieces";
    /// Sit down gracefully, then power the machine off. The prototype's Select long-press.
    pub const ROBOT_SHUTDOWN: &str = "robot.shutdown";
    /// Which drive mode this `robotd` is in: `walk` or `roller`.
    ///
    /// `[policy] mode` is where it starts; [`ROBOT_SET_MODE`] moves it while the robot runs, so
    /// this is a question with a changing answer rather than a startup constant. Exists so `padd`
    /// can shape its stick mapping to the mode without owning config it has no business reading.
    pub const ROBOT_MODE: &str = "robot.mode";

    /// Switch drive mode: `walk` or `roller`.
    ///
    /// Sent by the mode tags and by the app over Bluetooth — putting wheels on a duck is a thing
    /// you do in the room with it. Laser tracking, soccer and the duck on its own go off first,
    /// so the new mode does not start by chasing an old dot or ball; asked for the mode it is
    /// already in, nothing changes and nothing goes off. The robot returns to its home pose,
    /// loads the other mode's policies, and drives again; the config is untouched, so a reboot
    /// comes back in the configured mode.
    pub const ROBOT_SET_MODE: &str = "robot.setMode";

    /// What each policy slot is running, and where that file came from.
    ///
    /// Distinct from [`ROBOT_MODE`], which says which *set* of slots is in play. This says what
    /// is in them — and, when a load failed, what is in them instead of what was asked for.
    pub const ROBOT_POLICIES: &str = "robot.policies";

    /// The static geometry [`RobotState::frames`] and [`TofFrame`] are stated in — see
    /// [`ModelResult`]. A read; asked once per session.
    pub const ROBOT_MODEL: &str = "robot.model";

    /// The vet book: the robot's lifetime record — see [`crate::vetbook`]. A read.
    pub const ROBOT_VETBOOK: &str = "robot.vetbook";
    /// A dated line of free text in the vet book. Kept for the life of the robot.
    pub const ROBOT_VETBOOK_NOTE: &str = "robot.vetbookNote";
    /// Another daemon's counts and records since its last report, for the vet book — see
    /// [`crate::vetbook::VetbookTallyParams`]. Local daemons only.
    pub const ROBOT_VETBOOK_TALLY: &str = "robot.vetbookTally";

    /// The speaker level, percent — see [`VolumeResult`]. A read.
    pub const ROBOT_VOLUME: &str = "robot.volume";
    /// Set the speaker level: heard at once, and kept in `[audio] volume`.
    pub const ROBOT_SET_VOLUME: &str = "robot.setVolume";

    /// Put a different `.onnx` in one slot, or drop an override and go back to the default.
    ///
    /// Answered like [`ROBOT_SET_MODE`] and for the same reason: the swap happens at the home
    /// pose, seconds later, so the reply says the request was accepted and
    /// [`ROBOT_POLICIES`] says what came of it.
    pub const ROBOT_LOAD_POLICY: &str = "robot.loadPolicy";

    /// Re-read every policy slot from disk, whatever the paths say.
    ///
    /// Distinct from [`ROBOT_LOAD_POLICY`] because the paths do not change: installing a newer
    /// official set swaps a symlink underneath them, so every slot still resolves to the same
    /// string and a load would correctly conclude there is nothing to do. This is how the thing
    /// that swapped the symlink says otherwise.
    pub const ROBOT_RELOAD_POLICIES: &str = "robot.reloadPolicies";

    // ── policy.* ─────────────────────────────────────────────────────────────
    //
    // Served by `updaterd`, not `robotd`, and the split is the same one everywhere else here:
    // `robotd` says what it is *running*, `updaterd` is the thing with a network stack and is
    // therefore what asks the Hub what exists. `robotctl` must not link an HTTP client — it is on
    // the recovery path and its dependency list is deliberately short — so the fetch cannot live
    // in the CLI either. `docs/design/policy-channel-design.md` §8.

    /// Is there a newer policy set than the one installed?
    pub const POLICY_CHECK: &str = "policy.check";
    /// Install a policy set from the Hub and make it live.
    pub const POLICY_INSTALL: &str = "policy.install";
    /// Fetch one policy from any Hub repo into this robot's library.
    pub const POLICY_FETCH: &str = "policy.fetch";
    /// Search the Hub for policies.
    pub const POLICY_SEARCH: &str = "policy.search";

    // ── detector.* ───────────────────────────────────────────────────────────
    //
    // The duck detector's set, served by `updaterd` for `policy.*`'s reason. The answers are
    // `policy.*`'s types: a set is a set, whatever is in it.

    /// Is there a newer detector than the one installed? Params [`super::DetectorSelect`].
    pub const DETECTOR_CHECK: &str = "detector.check";
    /// Install a detector from the Hub, and restart `mediad` onto it. Params
    /// [`super::DetectorInstallParams`].
    pub const DETECTOR_INSTALL: &str = "detector.install";

    // ── chorale.* (updaterd) ─────────────────────────────────────────────────
    //
    // Pieces for the duck chorale that did not ship in the binary. Served by `updaterd` for
    // `policy.*`'s reason — it is the daemon with a network stack — and read by `robotd` from the
    // directory they land in.

    /// Fetch a MIDI score from a Hugging Face dataset, check a duck can sing it, and store it.
    /// Params [`super::ChoraleDownloadParams`], answer [`super::ChoralePiece`].
    pub const CHORALE_DOWNLOAD: &str = "chorale.download";
    /// Take a downloaded piece off the robot. Params [`super::ChoraleRemoveParams`], answer
    /// [`super::ChoralePiece`] — what was removed.
    pub const CHORALE_REMOVE: &str = "chorale.remove";

    // ── account.* ────────────────────────────────────────────────────────────
    //
    // Which Hugging Face account this robot belongs to. Served by `updaterd` for `policy.*`'s
    // reasons exactly — it is the daemon with a network stack, and `robotctl` must not link one —
    // and because the credential it stores is also what reaches a *private* Hub repo, which is
    // already this daemon's job.
    //
    // The account is what makes a robot reachable from outside the LAN: the relay proves the robot
    // belongs to an account, the rendezvous service shows a client only its own robots, and the
    // pair of those is the authorisation a bridged session arrives with.
    // `docs/design/remote-access-design.md` §2.

    /// Begin an OAuth device-code login. Answers immediately with a code to show somebody.
    pub const ACCOUNT_LOGIN: &str = "account.login";
    /// Which account this robot belongs to, and whether a login is in flight.
    pub const ACCOUNT_STATUS: &str = "account.status";
    /// Forget the account. The robot stops being reachable from outside the LAN.
    pub const ACCOUNT_LOGOUT: &str = "account.logout";

    /// Publish the vet book to the signed-in account, as a public dataset, and answer with the
    /// link to its card — see [`crate::VetbookShareResult`]. Served by `updaterd`, which holds the
    /// account and the network stack; the book itself comes from `robotd`.
    pub const VETBOOK_SHARE: &str = "vetbook.share";

    // ── os.* ─────────────────────────────────────────────────────────────────
    //
    // The operating system: the root filesystem, kernel and bootloader environment, written to
    // the inactive A/B slot by RAUC and booted on the next restart. Not a component of `update.*`
    // — that is the daemon release, swapped by a symlink with no reboot — because the two share
    // nothing but the word: no store, no `golden`, no units restarted, and a rollback that is a
    // reboot into the other slot.
    //
    // Served by `updaterd` for `policy.*`'s reason, and the work itself is the image's
    // `microduck-osupdate`, which also serves the LAN page on port 8090. One implementation, so
    // the phone, `duckctl`, the page and a shell on the robot cannot disagree about what an update
    // did. A board without that script — anything not built from `microduck_yocto` — answers
    // [`crate::code::NOT_SUPPORTED`].

    /// Which build each slot holds, what the channel offers, and how an update is going.
    pub const OS_STATUS: &str = "os.status";
    /// Ask the channel what is newest. Answers with the same [`crate::OsStatus`].
    pub const OS_CHECK: &str = "os.check";
    /// Download a build, install it to the other slot and reboot into it.
    ///
    /// Answers once the update is under way, not when it is done: it ends in a reboot, which
    /// takes the connection with it. Poll [`OS_STATUS`]; after the reboot, `last_result` says
    /// whether the new slot came up or the board rolled back.
    pub const OS_APPLY: &str = "os.apply";
    /// Reboot into the other slot as it is, with no download: the way back from an OS update.
    pub const OS_SWITCH: &str = "os.switch";
    /// The owner's switch for automatic OS updates, and the early ring of rollouts the robot
    /// joins. Answers with the [`crate::OsStatus`] that reads them back.
    ///
    /// Automatic updates come from Pollen's fleet server: installed in the background, started
    /// at the next boot. Off is for a demo that must not change over several boots, or an owner
    /// who updates by hand only ([`OS_APPLY`] still works); turning it off also puts back an
    /// update already waiting for the next boot. Both take effect at the robot's next check.
    pub const OS_SET: &str = "os.set";

    // ── telemetry.* ──────────────────────────────────────────────────────────
    //
    // Anonymous usage data, sent to PostHog: on by default, and this is the owner's switch.
    // Served by `updaterd`, which has the network stack and is up whenever the board is. What is
    // sent and what never is: `docs/robot/telemetry.md`.

    /// Whether this robot shares anonymous usage data.
    pub const TELEMETRY_STATUS: &str = "telemetry.status";
    /// Turn sharing on or off, at once and across reboots. Off also forgets the random robot id.
    pub const TELEMETRY_SET: &str = "telemetry.set";

    /// Turn the connection into a stream of [`ROBOT_STATE`] notifications.
    pub const ROBOT_SUBSCRIBE: &str = "robot.subscribe";
    /// Server → client. Never carries an `id`.
    ///
    /// One stream for every consumer — `robotctl monitor`, a digital-twin viewer, later the
    /// app through `mediad`. It replaces the prototype's five bespoke channels: a 180-byte
    /// binary frame on 9870, JPEG on 9871, a UDP command socket on 9872, maploc on
    /// 9874/9875, and the web hub's `/state.json`. Adding a field there meant editing four
    /// places that could silently disagree; here it is one struct, and older clients ignore
    /// what they do not recognise.
    pub const ROBOT_STATE: &str = "robot.state";
    // ── configd's side ───────────────────────────────────────────────────────
    //
    // Wifi and the robot's identity. Served by `configd` rather than `robotd` because config
    // must be reachable when the robot is dead — provisioning wifi is exactly what a client
    // needs when things are broken (`architecture.md` §3.1).
    //
    // NetworkManager owns the credentials; these methods drive it. We never store a PSK.

    /// What is the wifi doing — SSID, signal, addresses.
    pub const NET_STATUS: &str = "net.status";
    /// Which networks can this robot see?
    pub const NET_SCAN: &str = "net.scan";
    /// Join a network, storing it for next time.
    pub const NET_CONNECT: &str = "net.connect";
    /// Forget a stored network.
    pub const NET_FORGET: &str = "net.forget";

    /// Name, serial, uptime.
    pub const SYSTEM_INFO: &str = "system.info";
    /// What systemd says about each daemon, and which release each is running from.
    pub const SYSTEM_SERVICES: &str = "system.services";
    /// The tail of one unit's journal, for a client with no shell on the robot.
    pub const SYSTEM_LOGS: &str = "system.logs";
    /// Rename the robot. This is the name a phone sees.
    pub const SYSTEM_SET_NAME: &str = "system.setName";
    /// Store the shell colour and sticker pattern the owner says the robot has.
    pub const SYSTEM_SET_LOOKS: &str = "system.setLooks";
    /// Reboot, cleanly, through systemd.
    pub const SYSTEM_REBOOT: &str = "system.reboot";
    /// The Bluetooth pairing PIN. Never reachable over Bluetooth itself.
    pub const SYSTEM_PAIRING_PIN: &str = "system.pairingPin";
    /// Set the Bluetooth pairing PIN.
    pub const SYSTEM_SET_PAIRING_PIN: &str = "system.setPairingPin";
    /// Prove knowledge of the pairing PIN. Answered by the transport, not by a service.
    pub const SYSTEM_AUTHENTICATE: &str = "system.authenticate";

    // ── pad.* ────────────────────────────────────────────────────────────────
    //
    // A gamepad, as a *thing paired to the robot* rather than as a control transport. `padd`
    // reads the pad and sends intents; this namespace only decides which pad the board knows
    // about, which is a Bluetooth question and therefore `configd`'s (it is the service that
    // already owns the radio's configuration side, and the one running as root).
    //
    // Pairing is deliberately not `padd`'s own job: `padd` is an *unprivileged intent client*,
    // and the whole point of it having no privileged access is that it exercises the same API the
    // phone app will. Letting it configure BlueZ would have undone that.

    /// Which pads this robot knows, and whether `padd` is driving from one.
    pub const PAD_STATUS: &str = "pad.status";
    /// Pair the gamepad that is in pairing mode now.
    pub const PAD_PAIR: &str = "pad.pair";
    /// Forget a pad, so it stops reconnecting.
    pub const PAD_FORGET: &str = "pad.forget";
    pub const PAD_BINDINGS: &str = "pad.bindings";
    pub const PAD_BIND: &str = "pad.bind";
    pub const ROBOT_SKILLS: &str = "robot.skills";
    pub const ROBOT_SET_SKILL: &str = "robot.setSkill";
    pub const ROBOT_REMOVE_SKILL: &str = "robot.removeSkill";

    /// Subscribe to the raw input stream of the pad `padd` is driving from.
    ///
    /// **The one method in this namespace `padd` answers itself**, on [`super::socket::PAD`]
    /// rather than `configd`'s socket. That is not a lapse in the split above: the three calls
    /// before it are Bluetooth *configuration*, and this is the input device — which only the
    /// process already reading it can name, since it is the node gilrs picked.
    ///
    /// It exists for one question the rest of the system cannot answer. `padd` polls the last
    /// known stick value and keeps sending it at 50 Hz, so a radio that stops delivering reports
    /// still produces fresh intents: `robotd` sees a live driver, the deadman never fires, and the
    /// robot walks on a stale command. Nothing in `robot.state` can show that. The raw event
    /// stream can, because a report that never arrived leaves a measurable hole in the cadence.
    pub const PAD_INPUT: &str = "pad.input";

    /// One report from the pad, pushed after [`PAD_INPUT`].
    pub const PAD_REPORT: &str = "pad.report";

    // ── tof.* ────────────────────────────────────────────────────────────────
    /// Subscribe to the head ToF sensor's depth frames, on [`super::socket::TOF`].
    ///
    /// **The one method in this namespace, and `tofd` answers it itself.** Like
    /// the pad tap, this is a sensor stream on the socket of the daemon that owns
    /// the sensor — `robotd` is not in the path, because nothing in the control
    /// loop reads depth and putting perception in front of it would be the
    /// coupling `architecture.md` §1 splits `mediad` off to avoid.
    ///
    /// The answer describes the sensor (or says why there is none); frames then
    /// arrive as [`TOF_FRAME`] notifications until the connection closes.
    pub const TOF_STREAM: &str = "tof.stream";

    /// `btd` → `robotd`: subscribe to what to put on the air. Answered, then `robotd` streams
    /// [`CHORALE_BEACON`] notifications for as long as the connection lasts.
    ///
    /// The radio is `btd`'s and the behaviour is `robotd`'s, so neither can do this alone. This is
    /// the direction that needs a subscription rather than a call: `robotd` decides *when* the
    /// beacon changes, and it changes on the beat.
    pub const CHORALE_SUBSCRIBE: &str = "chorale.subscribe";
    /// `robotd` → `btd`: advertise this, or stop. A notification on a [`CHORALE_SUBSCRIBE`]
    /// stream; the params are [`super::ChoraleAdvertise`].
    pub const CHORALE_BEACON: &str = "chorale.beacon";
    /// `btd` → `robotd`: another duck's beacon was heard. A notification — the params are
    /// [`super::ChoraleHeard`].
    pub const CHORALE_HEARD: &str = "chorale.heard";

    /// One 8×8 depth frame, pushed after [`TOF_STREAM`].
    pub const TOF_FRAME: &str = "tof.frame";

    /// Subscribe to the head IMU. Served by `tofd` on `zero3` (the BMI088 on the HAT, same I²C
    /// bus as the ToF) and by `robotd` on `beta` (the face board's LSM6DSV16X); the other daemon
    /// answers with `unavailable` naming the right one. The answer describes the sensor, then
    /// [`HEAD_IMU_FRAME`] notifications arrive until the connection closes.
    pub const HEAD_IMU_STREAM: &str = "head_imu.stream";

    /// One head-IMU sample, pushed after [`HEAD_IMU_STREAM`].
    pub const HEAD_IMU_FRAME: &str = "head_imu.frame";

    // ── map.* ────────────────────────────────────────────────────────────────
    //
    // `mapd`'s, on [`super::socket::MAP`]. It builds the map from `robot.state` and `tof.frame`,
    // the way any client could, and owns nothing else: the robot does not need it to walk.

    /// Where the robot is in its map, whether it knows, and how big the map is.
    pub const MAP_STATUS: &str = "map.status";
    /// Subscribe to the pose: answered with the status, then [`MAP_STATE`] notifications at a few
    /// hertz until the connection closes.
    pub const MAP_STREAM: &str = "map.stream";
    /// One pose update, pushed after [`MAP_STREAM`].
    pub const MAP_STATE: &str = "map.state";
    /// The map itself, as an occupancy grid.
    pub const MAP_GRID: &str = "map.grid";
    /// Forget the map and start a new one from where the robot stands.
    pub const MAP_WIPE: &str = "map.wipe";
}

/// JSON-RPC error codes.
///
/// -32768..-32000 is spec-reserved; application errors use a private range. The
/// distinctions let a client act: retry on [`BUSY`], report "correctly refused" rather
/// than "something broke".
pub mod code {
    // Spec-reserved.
    pub const PARSE_ERROR: i32 = -32700;
    pub const INVALID_REQUEST: i32 = -32600;
    pub const METHOD_NOT_FOUND: i32 = -32601;
    pub const INVALID_PARAMS: i32 = -32602;
    pub const INTERNAL_ERROR: i32 = -32603;

    // Application-specific.
    pub const BUSY: i32 = 1;
    pub const UNKNOWN_COMPONENT: i32 = 2;
    /// Retired: nothing emits this any more. A version *difference* is logged and served, and
    /// what refuses is the route that is genuinely missing — see [`super::API_VERSION`].
    ///
    /// The constant stays, and the number is not reused, because a board running an `updaterd`
    /// from 0.5.1 or earlier still answers `hello` with it and `robotctl` still maps it to an
    /// exit status. Deleting it would make that board's refusal read as a generic failure.
    pub const PROTOCOL_MISMATCH: i32 = 3;
    pub const PREFLIGHT_FAILED: i32 = 4;
    pub const NETWORK: i32 = 5;
    pub const VERIFICATION_FAILED: i32 = 6;
    pub const INCOMPATIBLE: i32 = 7;
    pub const HOOK_FAILED: i32 = 8;
    pub const HEALTH_CHECK_FAILED: i32 = 9;
    /// Update failed *and* rollback failed. Distinct so support sees the most serious
    /// outcome immediately.
    pub const ROLLBACK_FAILED: i32 = 10;
    /// The component exists but that version is not installed — as opposed to
    /// [`UNKNOWN_COMPONENT`], "no such robot part".
    pub const NOT_INSTALLED: i32 = 11;
    /// A newer version is installed and the request would move backwards.
    pub const WOULD_DOWNGRADE: i32 = 12;
    /// Verified, but larger than the configured archive limits allow.
    pub const ARCHIVE_TOO_LARGE: i32 = 13;
    /// The caller may connect but may not perform this operation — "ask an
    /// administrator", not "something broke".
    pub const PERMISSION_DENIED: i32 = 14;
    /// This board cannot do what was asked at all, whatever the arguments — an `os.*` call on a
    /// board whose image has no A/B slots. Not [`METHOD_NOT_FOUND`]: the daemon has the route,
    /// and upgrading the app would not change the answer.
    pub const NOT_SUPPORTED: i32 = 15;
    /// An update refused only because a WebRTC peer is connected and it would drop them. Its own
    /// code, not [`PREFLIGHT_FAILED`], because a client answers it differently from every other
    /// refusal: it asks its user whether to drop them, and on yes sends the same call again with
    /// `interrupt_sessions`. Matching a message would break the first time it was reworded.
    pub const SESSIONS_CONNECTED: i32 = 16;
}

/// Request identifier. `None` on a [`Request`] makes it a notification.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum Id {
    Number(u64),
    Text(String),
}

// ── calls ────────────────────────────────────────────────────────────────────

/// A method together with its parameters.
///
/// Every request is built from one of these and read back as one, so a method can never be
/// paired with another method's parameters — the drift this crate exists to prevent.
#[derive(Debug, Clone, PartialEq)]
pub enum Call {
    /// Version handshake. The first call on a connection.
    Hello(HelloParams),

    // ── update.* ─────────────────────────────────────────────────────────────
    Check(ComponentParams),
    Apply(ApplyParams),
    Rollback(ComponentParams),
    ResetToGolden(ComponentParams),
    Select(SelectParams),
    Pin(PinParams),
    Status,
    ListInstalled(ComponentParams),
    Log(LogParams),
    /// One run's full transcript. `update.log` says which runs exist; this says what one did.
    Show(ShowParams),
    /// Turns the connection into a stream of [`method::PROGRESS`] notifications.
    Subscribe,

    // ── robot.* ──────────────────────────────────────────────────────────────
    RobotSafeToRestart,
    RobotHealth,
    RobotModelApi,

    // ── intents ──────────────────────────────────────────────────────────────
    /// Continuous. Send as a notification.
    RobotMove(MoveParams),
    /// Continuous. Send as a notification.
    RobotHead(HeadParams),
    /// Discrete. Send as a request; the answer is [`LookResult`].
    RobotLook(LookParams),
    RobotStop,
    RobotEnable(EnableParams),
    /// Power the joints and ramp to the home pose. No policy needed.
    RobotInit,
    /// Cut power to the joints. The robot collapses if nothing holds it.
    RobotRelax,
    /// Reboot servos (all of them, or the ids named), then limp. See [`method::ROBOT_REBOOT_MOTORS`].
    RobotRebootMotors(RebootMotorsParams),
    /// Sit, ease into the rest pose, then torque off and reboot. See [`method::ROBOT_REST`].
    RobotRest,
    /// Run a one-shot skill, or toggle sit↔stand.
    RobotDo(DoParams),
    /// Standing body pose. Continuous. Send as a notification.
    RobotPose(PoseParams),
    /// Mouth opening. Continuous. Send as a notification.
    RobotMouth(MouthParams),
    /// Walk to a pose with planned footsteps. See [`method::ROBOT_FOOTSTEP_GOAL`].
    RobotFootstepGoal(FootstepGoalParams),
    /// Walk a scripted footstep pattern. See [`method::ROBOT_FOOTSTEPS`].
    RobotFootsteps(FootstepsParams),
    /// Stop walking on footsteps. See [`method::ROBOT_FOOTSTEP_STOP`].
    RobotFootstepStop,
    /// Play a voice-bank sound.
    RobotSound(SoundParams),
    /// Switch the flashlight. See [`method::ROBOT_FLASHLIGHT`].
    RobotFlashlight(FlashlightParams),
    /// Pick the ToF theremin up or put it down. Discrete; the answer is [`ThereminResult`].
    RobotTheremin(ThereminParams),
    /// Switch laser tracking on or off. Discrete; the answer is [`LaserTrackResult`].
    RobotLaserTrack(LaserTrackParams),
    /// Keep estimating where the object on the floor is. Discrete; the answer is
    /// [`IntentResult`], and the estimate is in [`RobotState::object`].
    RobotObject(ObjectAskParams),
    /// Have the robot to yourself for a while. Discrete; the answer is [`IntentResult`].
    RobotReserve(ReserveParams),
    /// Fetch the object on the floor, or stop fetching. Discrete; the answer is
    /// [`IntentResult`], and what it is doing is in [`RobotState::fetch`].
    RobotFetch(FetchParams),
    /// Soccer mode and autonomous soccer. Discrete; the answer is [`IntentResult`].
    RobotSoccer(SoccerParams),
    /// The duck on its own, on or off. Discrete; the answer is [`IntentResult`].
    RobotAutonomous(AutonomyParams),
    /// Start or stop looking for other ducks to sing with. Discrete; the answer is
    /// [`ChoraleResult`].
    RobotChorale(ChoraleParams),
    /// What it can sing; see [`method::ROBOT_CHORALE_PIECES`].
    RobotChoralePieces,
    /// `btd` subscribing to what it should advertise. Answered, then a stream of
    /// [`method::CHORALE_BEACON`] notifications.
    ChoraleSubscribe,
    /// `robotd` telling `btd` what to advertise. A notification.
    ChoraleBeaconSet(ChoraleAdvertise),
    /// `btd` telling `robotd` what it heard. A notification.
    ChoraleHeard(ChoraleHeard),
    /// Sit down, then power the machine off.
    RobotShutdown,
    /// Which drive mode this robotd runs: walk or roller.
    RobotMode,
    /// Switch drive mode; see [`method::ROBOT_SET_MODE`].
    RobotSetMode(SetModeParams),
    /// What each policy slot runs; see [`method::ROBOT_POLICIES`].
    RobotPolicies,
    /// Static robot geometry for a mapper; see [`method::ROBOT_MODEL`].
    RobotModel,
    /// The lifetime record; see [`method::ROBOT_VETBOOK`].
    RobotVetbook,
    /// Write a note in it; see [`method::ROBOT_VETBOOK_NOTE`].
    RobotVetbookNote(vetbook::VetbookNoteParams),
    /// Add another daemon's counts to it; see [`method::ROBOT_VETBOOK_TALLY`].
    RobotVetbookTally(vetbook::VetbookTallyParams),
    /// The speaker level; see [`method::ROBOT_VOLUME`].
    RobotVolume,
    /// Set it; see [`method::ROBOT_SET_VOLUME`].
    RobotSetVolume(VolumeParams),
    /// Load one slot, or reset it; see [`method::ROBOT_LOAD_POLICY`].
    RobotLoadPolicy(LoadPolicyParams),
    /// Re-read every slot from disk; see [`method::ROBOT_RELOAD_POLICIES`].
    RobotReloadPolicies,

    // ── policy.* ─────────────────────────────────────────────────────────────
    /// What is installed and what the Hub offers; see [`method::POLICY_CHECK`].
    PolicyCheck,
    /// Install a set and make it live; see [`method::POLICY_INSTALL`].
    PolicyInstall(PolicyInstallParams),
    /// Fetch one policy into the library; see [`method::POLICY_FETCH`].
    PolicyFetch(PolicyFetchParams),
    /// Search the Hub; see [`method::POLICY_SEARCH`].
    PolicySearch(PolicySearchParams),

    // ── detector.* ───────────────────────────────────────────────────────────
    /// What detector is installed and what the Hub offers; see [`method::DETECTOR_CHECK`].
    DetectorCheck(DetectorSelect),
    /// Install a detector and restart `mediad` onto it; see [`method::DETECTOR_INSTALL`].
    DetectorInstall(DetectorInstallParams),

    // ── chorale.* (updaterd) ─────────────────────────────────────────────────
    /// Download a piece; see [`method::CHORALE_DOWNLOAD`].
    ChoraleDownload(ChoraleDownloadParams),
    /// Remove one; see [`method::CHORALE_REMOVE`].
    ChoraleRemove(ChoraleRemoveParams),

    // ── account.* ────────────────────────────────────────────────────────────
    /// Start a device-code login; see [`method::ACCOUNT_LOGIN`].
    AccountLogin(AccountLoginParams),
    /// Who this robot belongs to; see [`method::ACCOUNT_STATUS`].
    AccountStatus,
    /// Forget the account; see [`method::ACCOUNT_LOGOUT`].
    AccountLogout,
    /// Publish the vet book; see [`method::VETBOOK_SHARE`].
    VetbookShare(VetbookShareParams),

    // ── os.* ─────────────────────────────────────────────────────────────────
    /// The slots and the channel; see [`method::OS_STATUS`].
    OsStatus,
    /// Ask the channel; see [`method::OS_CHECK`].
    OsCheck,
    /// Install a build and reboot into it; see [`method::OS_APPLY`].
    OsApply(OsApplyParams),
    /// Reboot into the other slot; see [`method::OS_SWITCH`].
    OsSwitch(OsSwitchParams),
    /// Automatic updates on or off, and the early ring; see [`method::OS_SET`].
    OsSet(OsSetParams),

    // ── telemetry.* ──────────────────────────────────────────────────────────
    /// Whether usage data is shared; see [`method::TELEMETRY_STATUS`].
    TelemetryStatus,
    /// Turn sharing on or off; see [`method::TELEMETRY_SET`].
    TelemetrySet(TelemetrySetParams),
    RobotSubscribe(SubscribeParams),
    // ── net.* ────────────────────────────────────────────────────────────────
    NetStatus,
    NetScan,
    NetConnect(NetConnectParams),
    NetForget(NetForgetParams),

    // ── system.* ─────────────────────────────────────────────────────────────
    SystemInfo,
    SystemServices,
    /// The tail of one unit's journal; see [`method::SYSTEM_LOGS`].
    SystemLogs(LogsParams),
    SystemSetName(SetNameParams),
    SystemSetLooks(SetLooksParams),
    SystemReboot,
    /// Read the pairing PIN.
    ///
    /// Exists so `btd` can answer a BLE passkey request without owning config. It must never be
    /// routed to BLE — a PIN an unpaired peer can read authorises nothing — and `btd`'s routing
    /// table has a test saying so.
    SystemPairingPin,
    SystemSetPairingPin(SetPairingPinParams),
    /// Prove knowledge of the robot's pairing PIN.
    ///
    /// Answered by the **transport** rather than by any service, which makes it unlike every
    /// other call here. BLE cannot express a fixed, printed-on-the-robot passkey — the spec has
    /// the *displaying* side generate a random one, and a headless robot can display nothing — so
    /// the PIN check moved from the link layer to this one, where we define the rules. See
    /// `docs/design/app-path-design.md` §5.
    SystemAuthenticate(AuthenticateParams),

    // ── pad.* ────────────────────────────────────────────────────────────────
    PadStatus,
    PadPair(PadPairParams),
    PadForget(PadForgetParams),
    PadBindings,
    PadBind(PadBindParams),
    RobotSkills,
    RobotSetSkill(SkillParams),
    RobotRemoveSkill(SkillNameParams),
    /// Subscribe to the raw pad input stream. Answered by `padd`, not `configd`.
    PadInput,
    /// Subscribe to the ToF depth stream. Answered by `tofd`.
    TofStream,
    /// Subscribe to the head IMU (`tofd` on zero3, `robotd` on beta); see
    /// [`method::HEAD_IMU_STREAM`].
    HeadImuStream,
    /// Write a text onto the next tag touched; see [`method::NFC_WRITE`]. Answered by `nfcd`.
    NfcWrite(NfcWriteParams),
    /// Read the next tag touched; see [`method::NFC_READ`]. Answered by `nfcd`.
    NfcRead(NfcReadParams),
    /// Act on no tag for a while; see [`method::NFC_HOLD`]. Answered by `nfcd`.
    NfcHold(NfcHoldParams),
    /// The photos kept; see [`method::PHOTO_LIST`]. Answered by `nfcd`.
    PhotoList,
    /// A chunk of one photo; see [`method::PHOTO_GET`]. Answered by `nfcd`.
    PhotoGet(PhotoGetParams),
    /// Delete one photo; see [`method::PHOTO_DELETE`]. Answered by `nfcd`.
    PhotoDelete(PhotoDeleteParams),
    /// Take a photo; see [`method::PHOTO_TAKE`]. Answered by `nfcd`.
    PhotoTake,
    /// Take a picture now, quietly; see [`method::PHOTO_SNAP`]. Answered by `nfcd`.
    PhotoSnap(PhotoSnapParams),
    /// Answered by `mapd`; see [`method::MAP_STATUS`].
    MapStatus,
    MapStream,
    MapGrid(MapGridParams),
    MapWipe,
}

/// The service that owns the answer to a call.
///
/// One socket per service, connected directly — there is no broker (`architecture.md` §2.2). A
/// transport adapter holds connections to the services whose calls it carries, and to no others:
/// `btd` holds four, and `padd` being absent from them is deliberate rather than incidental —
/// `padd` is the unprivileged client whose whole value is having no special access.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Service {
    /// `updaterd`, at [`DEFAULT_SOCKET`].
    Updater,
    /// `robotd` — the control loop.
    Robot,
    /// `configd` — wifi, identity, the pairing PIN, gamepad bonding.
    Config,
    /// `padd` — the raw gamepad input stream.
    Pad,
    /// `tofd` — the depth stream.
    Tof,
    /// `nfcd` — writing and reading a tag.
    Nfc,
    /// `mapd` — the map and the pose in it.
    Map,
}

/// How long answering a call holds a connection, and therefore which connection carries it.
///
/// **Every service here serves one connection one request at a time.** So a single connection per
/// service would put every call on one queue behind the slowest thing on it, and two orderings a
/// client reaches for first are broken by that:
///
/// - `update.apply` then `update.status` — the status line waits in a socket `updaterd` will not
///   read for minutes, so the client times out having heard nothing while the robot is fine.
/// - `update.subscribe` then `update.apply` — worse. The subscription owns its connection until
///   the peer goes away and never reads another request, so the apply is written into a socket
///   nobody reads: it never runs, never replies and never errors. An update the owner asked for
///   that the robot silently did not perform.
///
/// Grouping by *how long a call holds a connection* and giving each group its own is what fixes
/// both. It is at most four sockets per service per session, which costs nothing and is bounded
/// without bookkeeping — the alternative, a connection per call, needs the adapter to know when a
/// call ended, which needs it to parse replies. It deliberately never does.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Lane {
    /// Answers as fast as the daemon can look something up.
    Prompt,
    /// Seconds: a read that goes to the network or sweeps a radio.
    Slow,
    /// As long as it takes, and it changes the robot: an update, joining a network, bonding a pad.
    Operation,
    /// Never answers. The service writes notifications until the peer goes away.
    Stream,
}

impl Call {
    /// The wire method name.
    pub fn method(&self) -> &'static str {
        match self {
            Call::Hello(_) => method::HELLO,
            Call::Check(_) => method::CHECK,
            Call::Apply(_) => method::APPLY,
            Call::Rollback(_) => method::ROLLBACK,
            Call::ResetToGolden(_) => method::RESET_TO_GOLDEN,
            Call::Select(_) => method::SELECT,
            Call::Pin(_) => method::PIN,
            Call::Status => method::STATUS,
            Call::ListInstalled(_) => method::LIST_INSTALLED,
            Call::Log(_) => method::LOG,
            Call::Show(_) => method::SHOW,
            Call::Subscribe => method::SUBSCRIBE,
            Call::RobotSafeToRestart => method::ROBOT_SAFE_TO_RESTART,
            Call::RobotHealth => method::ROBOT_HEALTH,
            Call::RobotModelApi => method::ROBOT_MODEL_API,
            Call::RobotMove(_) => method::ROBOT_MOVE,
            Call::RobotHead(_) => method::ROBOT_HEAD,
            Call::RobotLook(_) => method::ROBOT_LOOK,
            Call::RobotStop => method::ROBOT_STOP,
            Call::RobotEnable(_) => method::ROBOT_ENABLE,
            Call::RobotInit => method::ROBOT_INIT,
            Call::RobotRelax => method::ROBOT_RELAX,
            Call::RobotRebootMotors(_) => method::ROBOT_REBOOT_MOTORS,
            Call::RobotRest => method::ROBOT_REST,
            Call::RobotDo(_) => method::ROBOT_DO,
            Call::RobotPose(_) => method::ROBOT_POSE,
            Call::RobotMouth(_) => method::ROBOT_MOUTH,
            Call::RobotFootstepGoal(_) => method::ROBOT_FOOTSTEP_GOAL,
            Call::RobotFootsteps(_) => method::ROBOT_FOOTSTEPS,
            Call::RobotFootstepStop => method::ROBOT_FOOTSTEP_STOP,
            Call::RobotSound(_) => method::ROBOT_SOUND,
            Call::RobotFlashlight(_) => method::ROBOT_FLASHLIGHT,
            Call::RobotTheremin(_) => method::ROBOT_THEREMIN,
            Call::RobotLaserTrack(_) => method::ROBOT_LASER_TRACK,
            Call::RobotObject(_) => method::ROBOT_OBJECT,
            Call::RobotReserve(_) => method::ROBOT_RESERVE,
            Call::RobotFetch(_) => method::ROBOT_FETCH,
            Call::NfcWrite(_) => method::NFC_WRITE,
            Call::NfcRead(_) => method::NFC_READ,
            Call::NfcHold(_) => method::NFC_HOLD,
            Call::PhotoList => method::PHOTO_LIST,
            Call::PhotoGet(_) => method::PHOTO_GET,
            Call::PhotoDelete(_) => method::PHOTO_DELETE,
            Call::PhotoSnap(_) => method::PHOTO_SNAP,
            Call::PhotoTake => method::PHOTO_TAKE,
            Call::RobotSoccer(_) => method::ROBOT_SOCCER,
            Call::RobotAutonomous(_) => method::ROBOT_AUTONOMOUS,
            Call::RobotChorale(_) => method::ROBOT_CHORALE,
            Call::RobotChoralePieces => method::ROBOT_CHORALE_PIECES,
            Call::ChoraleSubscribe => method::CHORALE_SUBSCRIBE,
            Call::ChoraleBeaconSet(_) => method::CHORALE_BEACON,
            Call::ChoraleHeard(_) => method::CHORALE_HEARD,
            Call::RobotShutdown => method::ROBOT_SHUTDOWN,
            Call::RobotMode => method::ROBOT_MODE,
            Call::RobotSetMode(_) => method::ROBOT_SET_MODE,
            Call::RobotPolicies => method::ROBOT_POLICIES,
            Call::RobotModel => method::ROBOT_MODEL,
            Call::RobotVetbook => method::ROBOT_VETBOOK,
            Call::RobotVetbookNote(_) => method::ROBOT_VETBOOK_NOTE,
            Call::RobotVetbookTally(_) => method::ROBOT_VETBOOK_TALLY,
            Call::RobotVolume => method::ROBOT_VOLUME,
            Call::RobotSetVolume(_) => method::ROBOT_SET_VOLUME,
            Call::RobotLoadPolicy(_) => method::ROBOT_LOAD_POLICY,
            Call::RobotReloadPolicies => method::ROBOT_RELOAD_POLICIES,
            Call::PolicyCheck => method::POLICY_CHECK,
            Call::PolicyInstall(_) => method::POLICY_INSTALL,
            Call::PolicyFetch(_) => method::POLICY_FETCH,
            Call::PolicySearch(_) => method::POLICY_SEARCH,
            Call::DetectorCheck(_) => method::DETECTOR_CHECK,
            Call::DetectorInstall(_) => method::DETECTOR_INSTALL,
            Call::ChoraleDownload(_) => method::CHORALE_DOWNLOAD,
            Call::ChoraleRemove(_) => method::CHORALE_REMOVE,
            Call::AccountLogin(_) => method::ACCOUNT_LOGIN,
            Call::AccountStatus => method::ACCOUNT_STATUS,
            Call::AccountLogout => method::ACCOUNT_LOGOUT,
            Call::VetbookShare(_) => method::VETBOOK_SHARE,
            Call::OsStatus => method::OS_STATUS,
            Call::OsCheck => method::OS_CHECK,
            Call::OsApply(_) => method::OS_APPLY,
            Call::OsSwitch(_) => method::OS_SWITCH,
            Call::OsSet(_) => method::OS_SET,
            Call::TelemetryStatus => method::TELEMETRY_STATUS,
            Call::TelemetrySet(_) => method::TELEMETRY_SET,
            Call::RobotSubscribe(_) => method::ROBOT_SUBSCRIBE,
            Call::NetStatus => method::NET_STATUS,
            Call::NetScan => method::NET_SCAN,
            Call::NetConnect(_) => method::NET_CONNECT,
            Call::NetForget(_) => method::NET_FORGET,
            Call::SystemInfo => method::SYSTEM_INFO,
            Call::SystemServices => method::SYSTEM_SERVICES,
            Call::SystemLogs(_) => method::SYSTEM_LOGS,
            Call::SystemSetName(_) => method::SYSTEM_SET_NAME,
            Call::SystemSetLooks(_) => method::SYSTEM_SET_LOOKS,
            Call::SystemReboot => method::SYSTEM_REBOOT,
            Call::SystemPairingPin => method::SYSTEM_PAIRING_PIN,
            Call::SystemSetPairingPin(_) => method::SYSTEM_SET_PAIRING_PIN,
            Call::SystemAuthenticate(_) => method::SYSTEM_AUTHENTICATE,
            Call::PadStatus => method::PAD_STATUS,
            Call::PadPair(_) => method::PAD_PAIR,
            Call::PadForget(_) => method::PAD_FORGET,
            Call::PadBindings => method::PAD_BINDINGS,
            Call::PadBind(_) => method::PAD_BIND,
            Call::RobotSkills => method::ROBOT_SKILLS,
            Call::RobotSetSkill(_) => method::ROBOT_SET_SKILL,
            Call::RobotRemoveSkill(_) => method::ROBOT_REMOVE_SKILL,
            Call::PadInput => method::PAD_INPUT,
            Call::TofStream => method::TOF_STREAM,
            Call::HeadImuStream => method::HEAD_IMU_STREAM,
            Call::MapStatus => method::MAP_STATUS,
            Call::MapStream => method::MAP_STREAM,
            Call::MapGrid(_) => method::MAP_GRID,
            Call::MapWipe => method::MAP_WIPE,
        }
    }

    /// Does this change the robot's software?
    ///
    /// `updaterd` authorises exactly these against the caller's uid/gid; read-only calls
    /// are ungated, so support can inspect a robot it is not allowed to change.
    pub fn is_mutating(&self) -> bool {
        matches!(
            self,
            Call::Apply(_)
                | Call::Rollback(_)
                | Call::ResetToGolden(_)
                | Call::Select(_)
                | Call::Pin(_)
                // Changing the robot's *configuration* is mutating too. Joining a network is
                // not a read, and a reboot is the most disruptive thing a client can ask for.
                | Call::NetConnect(_)
                | Call::NetForget(_)
                | Call::SystemSetName(_)
                | Call::SystemSetLooks(_)
                | Call::SystemReboot
                | Call::SystemSetPairingPin(_)
                // Powering the machine off is at least as disruptive as rebooting it.
                | Call::RobotShutdown
                // Bonding a pad to this robot changes what may drive it, which is the most
                // consequential thing in this namespace — a paired pad can enable the policy.
                // `pad.status` is a read and stays ungated.
                | Call::PadPair(_)
                | Call::PadForget(_)
                // Replacing the policy set changes what drives fifteen servos, which is at least
                // as consequential as bonding a pad. `policy.check` is a read and stays ungated,
                // like `pad.status` and every other question about what a robot is.
                | Call::PolicyInstall(_)
                // Putting a stranger's network on the board is at least as consequential as
                // replacing the official set. `policy.search` and `policy.fetch`'s read-only
                // cousins stay ungated — asking what exists changes nothing.
                | Call::PolicyFetch(_)
                // Replacing the detector writes to the eMMC and restarts `mediad`, which drops
                // every video session. `detector.check` is a read and stays ungated.
                | Call::DetectorInstall(_)
                // Replacing the operating system, and booting the other one. The most
                // consequential pair in this list by the measure this gate exists for: both end
                // in a reboot, and what comes back is a different root filesystem. `os.status`
                // and `os.check` are reads and stay ungated, like `update.check`.
                | Call::OsApply(_)
                | Call::OsSwitch(_)
                // Whether the OS updates itself, which is `update.pin`'s kind of decision: it
                // settles what software the robot runs for every boot after it.
                | Call::OsSet(_)
                // Signing the robot in binds it to a Hugging Face account, and signing it out
                // takes it away again. That is the most consequential pair here by one measure
                // nothing else in this list shares: it decides who can reach the robot *from
                // outside the building*, and it outlives every session and every reboot.
                // `account.status` is a read and stays ungated — a support engineer should be
                // able to ask which account a robot thinks it belongs to.
                | Call::AccountLogin(_)
                | Call::AccountLogout // Not `vetbook.share`. It changes nothing on the robot, and it publishes under an
                                      // account root already signed in — with a token the `robot` group can read, so
                                      // this gate would protect nothing and only put `sudo` in front of a share button.
                                      // Which transports may carry it is the route tables' decision, not this one.
                // Forgetting the map throws away what the robot learned of its home over hours,
                // and nothing brings it back. Asking where it is stays ungated.
                | Call::MapWipe
        )
    }

    /// The service that owns the answer to this call, and how long answering it holds a
    /// connection. `None` for a call no service answers.
    ///
    /// **This is a property of the call, not of a transport.** Who owns `net.connect` does not
    /// change depending on whether a phone asked over Bluetooth or a browser asked over a
    /// datachannel, and neither does the fact that `configd` will sit on the connection for the
    /// better part of a minute while it waits for NetworkManager. Whether a given transport may
    /// *make* the call is the separate question, and it stays with the transport — see
    /// `btd::route` for the one that exists, and `docs/design/remote-webrtc.md` §5 for why the two
    /// were split.
    ///
    /// It lives here, beside [`Call::mutates`], because it is the same kind of fact: something
    /// every adapter needs and none should decide for itself.
    pub fn destination(&self) -> Option<(Service, Lane)> {
        use Lane::*;
        use Service::*;
        Some(match self {
            // The version handshake. `updaterd` answers it because it is the service on the
            // recovery path — the one that must reply when the rest of the robot does not.
            Call::Hello(_) => (Updater, Prompt),

            // ── updaterd ────────────────────────────────────────────────────
            //
            // `Apply`, `Rollback` and `ResetToGolden` all move `current`, and `updaterd`
            // single-flights mutations behind a file lock and answers `BUSY` for a second one —
            // so sharing one lane is the behaviour to have rather than a compromise.
            Call::Apply(_) | Call::Rollback(_) | Call::Select(_) | Call::ResetToGolden(_) => {
                (Updater, Operation)
            }
            // Reaches the network to ask a mirror what exists, so seconds. Deliberately off
            // `Operation`: "is there an update?" asked during one has an immediate answer
            // (`BUSY`), and queueing it behind the update would turn that into a spinner that
            // resolves minutes later.
            Call::Check(_) => (Updater, Slow),
            // `update.status` falls back to a cached snapshot rather than waiting for the engine,
            // so it answers during an apply — which is wasted if the request is queued behind one.
            Call::Status => (Updater, Prompt),
            Call::Pin(_) | Call::Log(_) | Call::ListInstalled(_) => (Updater, Prompt),
            // Reads a file, like `log`. Bounded by the per-run caps `updater::transcript`
            // enforces at write time, so the answer cannot grow without limit however long
            // a hook talked for.
            Call::Show(_) => (Updater, Prompt),
            // `check` is one HTTP round trip. `install` downloads a policy set and then asks
            // `robotd` to reload, which is the same order of magnitude as a small update — long,
            // but bounded and not a stream.
            Call::PolicyCheck | Call::PolicyInstall(_) => (Updater, Prompt),
            // The same two, for the detector: one round trip, or a fourteen-megabyte download
            // and a `mediad` restart.
            Call::DetectorCheck(_) | Call::DetectorInstall(_) => (Updater, Prompt),
            // One small file, or one unlink.
            Call::ChoraleDownload(_) | Call::ChoraleRemove(_) => (Updater, Prompt),
            // `fetch` downloads one file and `search` is a single query; both are bounded and
            // neither streams.
            Call::PolicyFetch(_) | Call::PolicySearch(_) => (Updater, Prompt),
            // `login` is one HTTP round trip to Hugging Face and answers with the code to
            // show somebody; the *waiting* happens in a task `updaterd` owns, not on this
            // connection, so it is `Slow` for the round trip rather than `Stream` for the login.
            // That is the whole reason `login` returns a code instead of a token: a client that
            // backgrounds itself while its user reads the code — which is what a phone does when
            // it opens a browser — must be able to come back and ask `status`.
            Call::AccountLogin(_) => (Updater, Slow),
            // Both read or write local state only. `status` is asked on a poll while a login is
            // in flight, so it must not queue behind anything.
            Call::AccountStatus | Call::AccountLogout => (Updater, Prompt),
            // Three or four round trips to Hugging Face: a repo create and a commit, plus a read
            // of the book from `robotd` and of the name from `configd`.
            Call::VetbookShare(_) => (Updater, Slow),
            // `status` reads `rauc status` and two small files. It must answer while an OS update
            // is downloading, which is when a client asks it every few seconds.
            Call::OsStatus => (Updater, Prompt),
            // Two small downloads from the channel.
            Call::OsCheck => (Updater, Slow),
            // Both start the work and answer once it is under way — up to the first download's
            // worth of waiting, so a refusal the script makes at once comes back as an error
            // rather than as a phase. Long enough to want its own lane, and they change the robot.
            Call::OsApply(_) | Call::OsSwitch(_) => (Updater, Operation),
            // Writes a file or two, puts back at most one waiting update (`rauc status
            // mark-active`), then reads the status.
            Call::OsSet(_) => (Updater, Prompt),
            // A small file and a flag; the sending happens in a task `updaterd` owns.
            Call::TelemetryStatus | Call::TelemetrySet(_) => (Updater, Prompt),
            // Owns its connection until the peer goes away and never reads another request.
            Call::Subscribe => (Updater, Stream),

            // ── robotd ──────────────────────────────────────────────────────
            Call::RobotSafeToRestart
            | Call::RobotHealth
            | Call::RobotModelApi
            | Call::RobotPolicies
            | Call::RobotModel
            | Call::RobotVetbook
            | Call::RobotMode => (Robot, Prompt),
            // A small write to a file `robotd` already owns, done on the IPC side.
            Call::RobotVetbookNote(_) => (Robot, Prompt),
            // A merge into the book under its lock, and nothing else.
            Call::RobotVetbookTally(_) => (Robot, Prompt),
            // A read of the config, and a small write to it plus two `amixer` calls.
            Call::RobotVolume | Call::RobotSetVolume(_) => (Robot, Prompt),
            // Intents and one-shot skills. All fast: they store a value the control loop reads on
            // its next tick, and none of them waits for the robot to finish anything.
            Call::RobotMove(_)
            | Call::RobotHead(_)
            | Call::RobotLook(_)
            | Call::RobotStop
            | Call::RobotEnable(_)
            | Call::RobotInit
            | Call::RobotRelax
            | Call::RobotRebootMotors(_)
            | Call::RobotRest
            | Call::RobotDo(_)
            | Call::RobotPose(_)
            | Call::RobotMouth(_)
            | Call::RobotFootstepGoal(_)
            | Call::RobotFootsteps(_)
            | Call::RobotFootstepStop
            | Call::RobotSound(_)
            | Call::RobotFlashlight(_)
            | Call::RobotTheremin(_)
            | Call::RobotLaserTrack(_)
            | Call::RobotObject(_)
            | Call::RobotReserve(_)
            | Call::RobotFetch(_)
            | Call::RobotSoccer(_)
            | Call::RobotAutonomous(_)
            | Call::RobotChorale(_)
            | Call::RobotChoralePieces
            | Call::RobotSetMode(_)
            | Call::RobotLoadPolicy(_)
            | Call::RobotReloadPolicies
            | Call::RobotShutdown => (Robot, Prompt),
            Call::RobotSubscribe(_) => (Robot, Stream),
            // `btd` asking what to put on the air. The answering connection carries the beacon
            // stream down and `chorale.heard` notifications up.
            Call::ChoraleSubscribe => (Robot, Stream),

            // ── configd ─────────────────────────────────────────────────────
            Call::NetStatus
            | Call::NetForget(_)
            | Call::SystemInfo
            | Call::SystemServices
            | Call::SystemLogs(_)
            | Call::SystemSetName(_)
            | Call::SystemSetLooks(_)
            | Call::SystemReboot
            | Call::SystemPairingPin
            | Call::SystemSetPairingPin(_)
            | Call::PadStatus
            | Call::PadForget(_) => (Config, Prompt),

            // **The one place `pad.*` splits across two daemons.** Pairing is about the radio,
            // which `configd` owns. A binding is about what a button does to the robot, and
            // answering it needs two things only `robotd` has: the list of skills this robot
            // actually has, so a name can be refused rather than becoming a dead button, and the
            // config path it is already parsing. Its true sibling is `robot.loadPolicy`, not
            // `pad.pair`.
            //
            // Routing is per method throughout this table — `policy.*` goes to `updaterd` while
            // `robot.loadPolicy` goes to `robotd`, for the same concept — so this costs nothing
            // mechanically. It is only worth a comment because the name suggests otherwise.
            Call::PadBindings | Call::PadBind(_) => (Robot, Prompt),

            // The skill table. `robotd` writes it and reloads itself afterwards, so one call is
            // enough — and it is the daemon that has to accept the result either way.
            Call::RobotSkills | Call::RobotSetSkill(_) | Call::RobotRemoveSkill(_) => (Robot, Slow),
            // Re-sweeps the radio rather than returning the last scan.
            Call::NetScan => (Config, Slow),
            // `configd` polls NetworkManager for up to 45 seconds before calling a join failed,
            // and `pad.pair` waits on a gamepad for its whole timeout. Both hold the connection
            // for that long, which is what `Operation` is for — and why `net.status` must not be
            // queued behind them.
            Call::NetConnect(_) | Call::PadPair(_) => (Config, Operation),

            // ── padd and tofd ───────────────────────────────────────────────
            //
            // Both are streams, and both are named here even though the only transport that
            // exists today reaches neither: what a call *is* does not depend on who may ask it.
            Call::PadInput => (Pad, Stream),
            Call::TofStream => (Tof, Stream),
            Call::HeadImuStream => (Tof, Stream),

            // ── nfcd ────────────────────────────────────────────────────────
            //
            // Waits for somebody to touch a tag, up to the timeout it was given: seconds, so its
            // own lane.
            Call::NfcWrite(_) | Call::NfcRead(_) => (Nfc, Operation),
            // A flag and a deadline; nothing waits for a tag.
            Call::NfcHold(_) => (Nfc, Prompt),
            // A directory listing and a file read: milliseconds, and a preview's first making is
            // one JPEG decoded and shrunk, well under a second.
            Call::PhotoList | Call::PhotoGet(_) | Call::PhotoDelete(_) => (Nfc, Prompt),
            // Answered once the sequence has started — one `robot.state` read to see the robot is
            // free — not once the picture is kept.
            Call::PhotoTake => (Nfc, Prompt),
            // Answered once the picture is asked for; the frame is read on a thread of its own.
            Call::PhotoSnap(_) => (Nfc, Prompt),
            // ── mapd ────────────────────────────────────────────────────────
            //
            // Status and grid are lookups of what the mapper already holds; the grid is rendered
            // on demand, a few milliseconds for a house. A wipe deletes a file.
            Call::MapStatus | Call::MapGrid(_) | Call::MapWipe => (Map, Prompt),
            Call::MapStream => (Map, Stream),

            // ── answered by no service ──────────────────────────────────────
            //
            // The PIN check belongs to the transport, which is the whole point of it: BLE cannot
            // express a fixed passkey printed on a robot, so the check moved up a layer to where
            // we define the rules (`docs/design/app-path-design.md` §5). A transport that does not
            // gate anything simply never sees this call.
            Call::SystemAuthenticate(_) => return None,
            // These two never dial a service: they travel inside the connection that
            // `chorale.subscribe` opened — the beacon stream down, what the radio heard up.
            Call::ChoraleBeaconSet(_) | Call::ChoraleHeard(_) => return None,
        })
    }

    /// The component this call is about, where it names one.
    pub fn component(&self) -> Option<&ComponentId> {
        match self {
            Call::Check(p)
            | Call::Rollback(p)
            | Call::ResetToGolden(p)
            | Call::ListInstalled(p) => Some(&p.component),
            Call::Apply(p) => Some(&p.component),
            Call::Select(p) => Some(&p.component),
            Call::Pin(p) => Some(&p.component),
            _ => None,
        }
    }

    /// Parameters as they go on the wire. Methods that take none send `{}`, so every
    /// request has the same shape.
    fn params(&self) -> Value {
        fn encode(params: &impl Serialize) -> Value {
            // Plain structs of strings, bools, ints and versions: this cannot fail.
            serde_json::to_value(params).unwrap_or(Value::Null)
        }
        match self {
            Call::Hello(p) => encode(p),
            Call::Check(p)
            | Call::Rollback(p)
            | Call::ResetToGolden(p)
            | Call::ListInstalled(p) => encode(p),
            Call::Apply(p) => encode(p),
            Call::Select(p) => encode(p),
            Call::Pin(p) => encode(p),
            Call::Log(p) => encode(p),
            Call::Show(p) => encode(p),
            Call::RobotMove(p) => encode(p),
            Call::RobotHead(p) => encode(p),
            Call::RobotLook(p) => encode(p),
            Call::RobotEnable(p) => encode(p),
            Call::RobotDo(p) => encode(p),
            Call::RobotRebootMotors(p) => encode(p),
            Call::RobotPose(p) => encode(p),
            Call::RobotMouth(p) => encode(p),
            Call::RobotFootstepGoal(p) => encode(p),
            Call::RobotFootsteps(p) => encode(p),
            Call::RobotSetMode(p) => encode(p),
            Call::RobotLoadPolicy(p) => encode(p),
            Call::PolicyInstall(p) => encode(p),
            Call::DetectorCheck(p) => encode(p),
            Call::DetectorInstall(p) => encode(p),
            Call::ChoraleDownload(p) => encode(p),
            Call::ChoraleRemove(p) => encode(p),
            Call::PolicyFetch(p) => encode(p),
            Call::PolicySearch(p) => encode(p),
            Call::AccountLogin(p) => encode(p),
            Call::VetbookShare(p) => encode(p),
            Call::OsApply(p) => encode(p),
            Call::OsSwitch(p) => encode(p),
            Call::OsSet(p) => encode(p),
            Call::TelemetrySet(p) => encode(p),
            Call::RobotSound(p) => encode(p),
            Call::RobotFlashlight(p) => encode(p),
            Call::RobotVetbookNote(p) => encode(p),
            Call::RobotVetbookTally(p) => encode(p),
            Call::RobotSetVolume(p) => encode(p),
            Call::RobotTheremin(p) => encode(p),
            Call::RobotLaserTrack(p) => encode(p),
            Call::RobotObject(p) => encode(p),
            Call::RobotReserve(p) => encode(p),
            Call::RobotFetch(p) => encode(p),
            Call::NfcWrite(p) => encode(p),
            Call::NfcRead(p) => encode(p),
            Call::NfcHold(p) => encode(p),
            Call::PhotoGet(p) => encode(p),
            Call::PhotoDelete(p) => encode(p),
            Call::PhotoSnap(p) => encode(p),
            Call::RobotSoccer(p) => encode(p),
            Call::RobotAutonomous(p) => encode(p),
            Call::RobotChorale(p) => encode(p),
            Call::ChoraleBeaconSet(p) => encode(p),
            Call::ChoraleHeard(p) => encode(p),
            Call::RobotSubscribe(p) => encode(p),
            Call::NetConnect(p) => encode(p),
            Call::NetForget(p) => encode(p),
            Call::SystemLogs(p) => encode(p),
            Call::SystemSetName(p) => encode(p),
            Call::SystemSetLooks(p) => encode(p),
            Call::SystemSetPairingPin(p) => encode(p),
            Call::SystemAuthenticate(p) => encode(p),
            Call::PadPair(p) => encode(p),
            Call::PadForget(p) => encode(p),
            Call::PadBind(p) => encode(p),
            Call::RobotSetSkill(p) => encode(p),
            Call::RobotRemoveSkill(p) => encode(p),
            Call::Status
            | Call::Subscribe
            | Call::RobotSafeToRestart
            | Call::RobotHealth
            | Call::RobotModelApi
            | Call::RobotStop
            | Call::RobotInit
            | Call::RobotRelax
            | Call::RobotRest
            | Call::RobotShutdown
            | Call::RobotPolicies
            | Call::RobotModel
            | Call::RobotVetbook
            | Call::RobotVolume
            | Call::RobotChoralePieces
            | Call::RobotReloadPolicies
            | Call::PolicyCheck
            | Call::AccountStatus
            | Call::AccountLogout
            | Call::OsStatus
            | Call::OsCheck
            | Call::TelemetryStatus
            | Call::RobotFootstepStop
            | Call::RobotMode => Value::Object(serde_json::Map::new()),
            Call::NetStatus
            | Call::NetScan
            | Call::SystemInfo
            | Call::SystemServices
            | Call::SystemReboot
            | Call::SystemPairingPin
            | Call::PadStatus
            | Call::PadBindings
            | Call::RobotSkills
            | Call::PadInput
            | Call::TofStream
            | Call::HeadImuStream
            | Call::MapStatus
            | Call::MapStream
            | Call::MapWipe
            | Call::PhotoList
            | Call::PhotoTake
            | Call::ChoraleSubscribe => Value::Object(serde_json::Map::new()),
            Call::MapGrid(p) => encode(p),
        }
    }

    /// Decode a method name and parameters as they arrived.
    ///
    /// The two failures stay apart because a caller acts on them differently: an unknown
    /// method is [`code::METHOD_NOT_FOUND`], parameters that do not fit are
    /// [`code::INVALID_PARAMS`]. Methods taking no parameters ignore whatever arrived.
    fn parse(method_name: &str, params: Option<&Value>) -> Result<Self, Error> {
        fn decode<T: for<'de> Deserialize<'de>>(params: Option<&Value>) -> Result<T, Error> {
            serde_json::from_value(params.cloned().unwrap_or(Value::Null))
                .map_err(|e| Error::new(code::INVALID_PARAMS, e.to_string()))
        }

        Ok(match method_name {
            method::HELLO => Call::Hello(decode(params)?),
            method::CHECK => Call::Check(decode(params)?),
            method::APPLY => Call::Apply(decode(params)?),
            method::ROLLBACK => Call::Rollback(decode(params)?),
            method::RESET_TO_GOLDEN => Call::ResetToGolden(decode(params)?),
            method::SELECT => Call::Select(decode(params)?),
            method::PIN => Call::Pin(decode(params)?),
            method::STATUS => Call::Status,
            method::LIST_INSTALLED => Call::ListInstalled(decode(params)?),
            method::LOG => Call::Log(decode(params)?),
            method::SHOW => Call::Show(decode(params)?),
            method::SUBSCRIBE => Call::Subscribe,
            method::ROBOT_SAFE_TO_RESTART => Call::RobotSafeToRestart,
            method::ROBOT_HEALTH => Call::RobotHealth,
            method::ROBOT_MODEL_API => Call::RobotModelApi,
            method::ROBOT_MOVE => Call::RobotMove(decode(params)?),
            method::ROBOT_HEAD => Call::RobotHead(decode(params)?),
            method::ROBOT_LOOK => Call::RobotLook(decode(params)?),
            method::ROBOT_STOP => Call::RobotStop,
            method::ROBOT_ENABLE => Call::RobotEnable(decode(params)?),
            method::ROBOT_INIT => Call::RobotInit,
            method::ROBOT_RELAX => Call::RobotRelax,
            method::ROBOT_REBOOT_MOTORS => Call::RobotRebootMotors(decode(params)?),
            method::ROBOT_REST => Call::RobotRest,
            method::ROBOT_DO => Call::RobotDo(decode(params)?),
            method::ROBOT_POSE => Call::RobotPose(decode(params)?),
            method::ROBOT_MOUTH => Call::RobotMouth(decode(params)?),
            method::ROBOT_FOOTSTEP_GOAL => Call::RobotFootstepGoal(decode(params)?),
            method::ROBOT_FOOTSTEPS => Call::RobotFootsteps(decode(params)?),
            method::ROBOT_FOOTSTEP_STOP => Call::RobotFootstepStop,
            method::ROBOT_SOUND => Call::RobotSound(decode(params)?),
            method::ROBOT_FLASHLIGHT => Call::RobotFlashlight(decode(params)?),
            method::ROBOT_THEREMIN => Call::RobotTheremin(decode(params)?),
            method::ROBOT_LASER_TRACK => Call::RobotLaserTrack(decode(params)?),
            method::ROBOT_OBJECT => Call::RobotObject(decode(params)?),
            method::ROBOT_RESERVE => Call::RobotReserve(decode(params)?),
            method::ROBOT_FETCH => Call::RobotFetch(decode(params)?),
            method::NFC_WRITE => Call::NfcWrite(decode(params)?),
            method::NFC_READ => {
                let empty = Value::Object(serde_json::Map::new());
                Call::NfcRead(decode(params.or(Some(&empty)))?)
            }
            method::NFC_HOLD => Call::NfcHold(decode(params)?),
            method::PHOTO_LIST => Call::PhotoList,
            method::PHOTO_TAKE => Call::PhotoTake,
            method::PHOTO_GET => Call::PhotoGet(decode(params)?),
            method::PHOTO_DELETE => Call::PhotoDelete(decode(params)?),
            method::PHOTO_SNAP => Call::PhotoSnap(decode(params)?),
            method::ROBOT_SOCCER => Call::RobotSoccer(decode(params)?),
            method::ROBOT_AUTONOMOUS => Call::RobotAutonomous(decode(params)?),
            method::ROBOT_CHORALE => Call::RobotChorale(decode(params)?),
            method::ROBOT_CHORALE_PIECES => Call::RobotChoralePieces,
            method::CHORALE_SUBSCRIBE => Call::ChoraleSubscribe,
            method::CHORALE_BEACON => Call::ChoraleBeaconSet(decode(params)?),
            method::CHORALE_HEARD => Call::ChoraleHeard(decode(params)?),
            method::ROBOT_SHUTDOWN => Call::RobotShutdown,
            method::ROBOT_MODE => Call::RobotMode,
            method::ROBOT_SET_MODE => Call::RobotSetMode(decode(params)?),
            method::ROBOT_POLICIES => Call::RobotPolicies,
            method::ROBOT_MODEL => Call::RobotModel,
            method::ROBOT_VETBOOK => Call::RobotVetbook,
            method::ROBOT_VETBOOK_NOTE => Call::RobotVetbookNote(decode(params)?),
            method::ROBOT_VETBOOK_TALLY => Call::RobotVetbookTally(decode(params)?),
            method::ROBOT_VOLUME => Call::RobotVolume,
            method::ROBOT_SET_VOLUME => Call::RobotSetVolume(decode(params)?),
            method::ROBOT_LOAD_POLICY => Call::RobotLoadPolicy(decode(params)?),
            method::ROBOT_RELOAD_POLICIES => Call::RobotReloadPolicies,
            method::POLICY_CHECK => Call::PolicyCheck,
            method::POLICY_INSTALL => Call::PolicyInstall(decode(params)?),
            method::POLICY_FETCH => Call::PolicyFetch(decode(params)?),
            method::POLICY_SEARCH => Call::PolicySearch(decode(params)?),
            // Both optional throughout, so an absent `params` is the v70 call: the duck.
            method::DETECTOR_CHECK => {
                let empty = Value::Object(serde_json::Map::new());
                Call::DetectorCheck(decode(params.or(Some(&empty)))?)
            }
            method::DETECTOR_INSTALL => {
                let empty = Value::Object(serde_json::Map::new());
                Call::DetectorInstall(decode(params.or(Some(&empty)))?)
            }
            method::CHORALE_DOWNLOAD => Call::ChoraleDownload(decode(params)?),
            method::CHORALE_REMOVE => Call::ChoraleRemove(decode(params)?),
            method::ACCOUNT_LOGIN => Call::AccountLogin(decode(params)?),
            method::ACCOUNT_STATUS => Call::AccountStatus,
            method::ACCOUNT_LOGOUT => Call::AccountLogout,
            // Took no parameters before v45, so `null` and an absent member still mean the
            // default share — unlisted — rather than a refusal.
            method::VETBOOK_SHARE => Call::VetbookShare(match params {
                None | Some(Value::Null) => VetbookShareParams::default(),
                params => decode(params)?,
            }),
            method::OS_STATUS => Call::OsStatus,
            method::OS_CHECK => Call::OsCheck,
            // Every parameter is optional — `{"method":"os.apply"}` is "the channel's newest" — so
            // an absent `params` means the defaults, as for `pad.pair`.
            method::OS_APPLY => {
                let empty = Value::Object(serde_json::Map::new());
                Call::OsApply(decode(params.or(Some(&empty)))?)
            }
            method::OS_SWITCH => {
                let empty = Value::Object(serde_json::Map::new());
                Call::OsSwitch(decode(params.or(Some(&empty)))?)
            }
            method::OS_SET => Call::OsSet(decode(params)?),
            method::TELEMETRY_STATUS => Call::TelemetryStatus,
            method::TELEMETRY_SET => Call::TelemetrySet(decode(params)?),
            method::ROBOT_SUBSCRIBE => Call::RobotSubscribe(decode(params)?),
            method::NET_STATUS => Call::NetStatus,
            method::NET_SCAN => Call::NetScan,
            method::NET_CONNECT => Call::NetConnect(decode(params)?),
            method::NET_FORGET => Call::NetForget(decode(params)?),
            method::SYSTEM_INFO => Call::SystemInfo,
            method::SYSTEM_SERVICES => Call::SystemServices,
            method::SYSTEM_LOGS => Call::SystemLogs(decode(params)?),
            method::SYSTEM_SET_NAME => Call::SystemSetName(decode(params)?),
            method::SYSTEM_SET_LOOKS => Call::SystemSetLooks(decode(params)?),
            method::SYSTEM_REBOOT => Call::SystemReboot,
            method::SYSTEM_PAIRING_PIN => Call::SystemPairingPin,
            method::SYSTEM_SET_PAIRING_PIN => Call::SystemSetPairingPin(decode(params)?),
            method::SYSTEM_AUTHENTICATE => Call::SystemAuthenticate(decode(params)?),
            method::PAD_STATUS => Call::PadStatus,
            // The only method here whose parameters are *all* optional, so an absent `params`
            // member has to mean "defaults" rather than a parse error: `{"method":"pad.pair"}` is
            // the everyday call, and a hand-written client will send exactly that. Every other
            // method either needs its parameters or takes none at all, which is why this is one
            // line here rather than a change to `decode`.
            method::PAD_PAIR => {
                let empty = Value::Object(serde_json::Map::new());
                Call::PadPair(decode(params.or(Some(&empty)))?)
            }
            method::PAD_FORGET => Call::PadForget(decode(params)?),
            method::PAD_BINDINGS => Call::PadBindings,
            method::PAD_BIND => Call::PadBind(decode(params)?),
            method::ROBOT_SKILLS => Call::RobotSkills,
            method::ROBOT_SET_SKILL => Call::RobotSetSkill(decode(params)?),
            method::ROBOT_REMOVE_SKILL => Call::RobotRemoveSkill(decode(params)?),
            method::PAD_INPUT => Call::PadInput,
            method::TOF_STREAM => Call::TofStream,
            method::HEAD_IMU_STREAM => Call::HeadImuStream,
            method::MAP_STATUS => Call::MapStatus,
            method::MAP_STREAM => Call::MapStream,
            method::MAP_GRID => {
                let empty = Value::Object(serde_json::Map::new());
                Call::MapGrid(decode(params.or(Some(&empty)))?)
            }
            method::MAP_WIPE => Call::MapWipe,
            other => {
                return Err(Error::new(
                    code::METHOD_NOT_FOUND,
                    format!("unknown method {other:?}"),
                ));
            }
        })
    }
}

/// Fixtures for tests, in this crate and in its consumers.
///
/// Behind a feature so nothing here reaches a robot, and it adds no dependencies — this crate is
/// on the recovery path and its dependency list is deliberately three crates long.
///
/// It exists because two copies of [`every_call`] had already appeared, one here and one in
/// `btd::route`, and they had already drifted — 115 lines against 82. A third was about to be
/// written for `mediad`.
// `any(test, ...)` so this crate's own tests reach it without the feature being enabled, which is
// the difference between `cargo test -p duck-ipc-proto` working and not.
#[cfg(any(test, feature = "test-support"))]
pub mod test_support {
    use super::*;

    /// One of every [`Call`] variant, so a test cannot silently skip one.
    ///
    /// The exhaustive matches over [`Call`] — `method`, `destination`, and each transport's
    /// permission table — are what force this list to stay complete: a new variant breaks those
    /// builds, and whoever fixes them arrives here next.
    pub fn every_call() -> Vec<Call> {
        let component = ComponentId::new("daemon");
        let version = semver::Version::new(1, 4, 2);
        vec![
            Call::Hello(HelloParams {
                api_version: API_VERSION,
                client: Some("autod".into()),
            }),
            Call::Check(ComponentParams {
                component: component.clone(),
            }),
            Call::Apply(ApplyParams {
                component: component.clone(),
                target: Target::Exact(version.clone()),
                options: ApplyOptions {
                    dry_run: true,
                    interrupt_sessions: false,
                    from_dir: None,
                },
            }),
            Call::Rollback(ComponentParams {
                component: component.clone(),
            }),
            Call::ResetToGolden(ComponentParams {
                component: component.clone(),
            }),
            Call::Select(SelectParams {
                component: component.clone(),
                version: version.clone(),
            }),
            Call::Pin(PinParams {
                component: component.clone(),
                version: Some(version),
            }),
            Call::Status,
            Call::ListInstalled(ComponentParams { component }),
            Call::Log(LogParams { limit: 20 }),
            Call::Show(ShowParams { run: Some(42) }),
            Call::Subscribe,
            Call::RobotSafeToRestart,
            Call::RobotHealth,
            Call::RobotModelApi,
            Call::RobotMove(MoveParams {
                vx: 0.2,
                vy: -0.1,
                vyaw: 0.4,
            }),
            Call::RobotHead(HeadParams {
                neck_pitch: 0.35,
                head_pitch: -0.1,
                head_yaw: 0.2,
                head_roll: 0.0,
                alpha: Some(0.8),
            }),
            Call::RobotLook(LookParams {
                x: 1.0,
                y: 0.25,
                z: -0.1,
                neck_pitch: 0.2,
            }),
            Call::RobotStop,
            Call::RobotEnable(EnableParams {
                on: true,
                toggle: false,
            }),
            Call::RobotInit,
            Call::RobotRelax,
            Call::RobotRebootMotors(RebootMotorsParams { ids: vec![3, 11] }),
            Call::RobotRest,
            Call::RobotDo(DoParams {
                skill: "ground_pick".into(),
                command: None,
            }),
            Call::RobotPose(PoseParams {
                z: -0.01,
                roll: 0.05,
                pitch: -0.1,
                active: true,
            }),
            Call::RobotMouth(MouthParams { open: 0.5 }),
            Call::RobotFootstepGoal(FootstepGoalParams {
                x: 0.3,
                y: -0.1,
                yaw: 0.5,
                foot: Some(FootSide::Right),
                odom: false,
            }),
            Call::RobotFootsteps(FootstepsParams {
                steps: vec![Footstep {
                    foot: FootSide::Left,
                    x: 0.05,
                    y: 0.0475,
                    yaw: 0.1,
                }],
            }),
            Call::RobotFootstepStop,
            Call::RobotSound(SoundParams {
                tag: SoundTag::Chirp,
                hold: None,
                muffled: false,
            }),
            Call::RobotFlashlight(FlashlightParams {
                on: true,
                toggle: false,
                color: FlashlightColor::Cyan,
                brightness: Some(0.25),
            }),
            Call::RobotShutdown,
            Call::RobotAutonomous(AutonomyParams { active: true }),
            Call::RobotObject(ObjectAskParams {
                hold_ms: Some(3000),
                head: Some("track".into()),
                truth_m: None,
            }),
            Call::RobotFetch(FetchParams { stop: true }),
            Call::RobotReserve(ReserveParams {
                by: "photo".into(),
                hold_ms: 3000,
            }),
            Call::RobotMode,
            Call::RobotPolicies,
            Call::RobotModel,
            Call::RobotVetbook,
            Call::RobotVetbookNote(vetbook::VetbookNoteParams {
                text: "reglued the beak".into(),
            }),
            Call::RobotVolume,
            Call::RobotChoralePieces,
            Call::RobotSetVolume(VolumeParams { volume: 40 }),
            Call::RobotVetbookTally(vetbook::VetbookTallyParams {
                tallies: [(vetbook::key::PHOTOS.to_owned(), 1.0)].into(),
                ..Default::default()
            }),
            Call::RobotReloadPolicies,
            Call::PolicyCheck,
            Call::PolicyInstall(PolicyInstallParams {
                version: Some("v2".into()),
            }),
            Call::PolicyFetch(PolicyFetchParams {
                repo: "RemiFabre/microduck-flamingo-cycle".into(),
                revision: None,
                file: None,
            }),
            Call::PolicySearch(PolicySearchParams {
                query: "microduck".into(),
            }),
            Call::DetectorCheck(DetectorSelect {
                detector: Some("person".into()),
            }),
            Call::DetectorInstall(DetectorInstallParams {
                version: Some("v2".into()),
                detector: Some("person".into()),
            }),
            Call::ChoraleDownload(ChoraleDownloadParams {
                repo: "pollen-robotics/duck-strut".into(),
                revision: None,
                file: None,
            }),
            Call::ChoraleRemove(ChoraleRemoveParams { piece: 131 }),
            Call::AccountLogin(AccountLoginParams { force: false }),
            Call::AccountStatus,
            Call::AccountLogout,
            Call::VetbookShare(VetbookShareParams { listed: true }),
            Call::OsStatus,
            Call::OsCheck,
            Call::OsApply(OsApplyParams {
                build: Some("20261028093000".into()),
                interrupt_sessions: false,
            }),
            Call::OsSwitch(OsSwitchParams {
                interrupt_sessions: true,
            }),
            Call::OsSet(OsSetParams {
                auto_updates: Some(false),
                ring: Some(OsRing::BetaTester),
            }),
            Call::TelemetryStatus,
            Call::TelemetrySet(TelemetrySetParams { enabled: false }),
            Call::RobotLoadPolicy(LoadPolicyParams {
                slot: Some("walk".into()),
                path: Some("/var/lib/robot/policies/bouncy.onnx".into()),
            }),
            Call::RobotSubscribe(SubscribeParams { hz: Some(10) }),
            Call::NetStatus,
            Call::NetScan,
            Call::NetConnect(NetConnectParams {
                ssid: "Pollen Guest".into(),
                psk: Some("hunter2 with spaces".into()),
            }),
            Call::NetForget(NetForgetParams {
                ssid: "Old Network".into(),
            }),
            Call::SystemInfo,
            Call::SystemServices,
            Call::SystemLogs(LogsParams {
                unit: "robotd".into(),
                lines: 40,
                boot: -1,
            }),
            Call::SystemSetName(SetNameParams {
                name: "duck-01".into(),
            }),
            Call::SystemSetLooks(SetLooksParams {
                colour: "graphite".into(),
                pattern: "wave".into(),
            }),
            Call::SystemReboot,
            Call::SystemPairingPin,
            Call::SystemSetPairingPin(SetPairingPinParams {
                pin: "042042".into(),
            }),
            Call::SystemAuthenticate(AuthenticateParams {
                pin: "000000".into(),
            }),
            Call::PadStatus,
            Call::PadPair(PadPairParams {
                mac: Some("78:86:2E:BB:13:28".into()),
                timeout_seconds: Some(20),
            }),
            Call::PadForget(PadForgetParams {
                mac: "78:86:2E:BB:13:28".into(),
            }),
            Call::RobotSkills,
            Call::RobotSetSkill(SkillParams::default()),
            Call::RobotRemoveSkill(SkillNameParams {
                name: "polite-bow".into(),
            }),
            Call::PadBindings,
            Call::PadBind(PadBindParams {
                button: "x".into(),
                skill: Some("polite-bow".into()),
            }),
            Call::PadInput,
            Call::TofStream,
            Call::HeadImuStream,
            Call::NfcWrite(NfcWriteParams {
                text: "walk_mode".into(),
                timeout_s: Some(30),
            }),
            Call::NfcRead(NfcReadParams {
                timeout_s: Some(30),
            }),
            Call::NfcHold(NfcHoldParams {
                on: true,
                ttl_s: Some(30),
            }),
            Call::PhotoList,
            Call::PhotoGet(PhotoGetParams {
                name: "2026-11-11_14-03-27".into(),
                preview: true,
                offset: 16384,
                len: Some(4096),
            }),
            Call::PhotoDelete(PhotoDeleteParams {
                name: "2026-11-11_14-03-27-2".into(),
            }),
            Call::PhotoTake,
            Call::PhotoSnap(PhotoSnapParams {
                why: Some("a duck".into()),
            }),
            Call::MapStatus,
            Call::MapStream,
            Call::MapGrid(MapGridParams { res_m: Some(0.05) }),
            Call::MapWipe,
        ]
    }
}

// ── envelopes ────────────────────────────────────────────────────────────────

/// A request or a notification, as it appears on the wire.
///
/// `method` and `params` stay raw here so a server can tell an unknown method from
/// parameters it could not parse. Build one with [`Self::call`] or
/// [`Self::notify_progress`] and read it back with [`Self::as_call`] or
/// [`Self::as_progress`]: those are the typed paths.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Request {
    pub jsonrpc: String,
    /// Absent on a notification.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub id: Option<Id>,
    pub method: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub params: Option<Value>,
}

impl Request {
    pub fn call(id: Id, call: &Call) -> Self {
        Self {
            jsonrpc: JSONRPC_VERSION.to_owned(),
            id: Some(id),
            method: call.method().to_owned(),
            params: Some(call.params()),
        }
    }

    /// A call sent as a notification: no `id`, so no response is expected.
    ///
    /// This is how continuous intents travel. At 50 Hz a reply per message would be pure
    /// overhead, and there is nothing useful to say about a velocity that is superseded
    /// 20 ms later. Discrete intents use [`Self::call`] instead, because "refused, and here
    /// is why" is an answer the caller needs.
    pub fn notify(call: &Call) -> Self {
        Self {
            jsonrpc: JSONRPC_VERSION.to_owned(),
            id: None,
            method: call.method().to_owned(),
            params: Some(call.params()),
        }
    }

    /// A robot-state notification: no `id`, so no response is expected.
    pub fn notify_state(state: &RobotState) -> Self {
        Self {
            jsonrpc: JSONRPC_VERSION.to_owned(),
            id: None,
            method: method::ROBOT_STATE.to_owned(),
            params: Some(serde_json::to_value(state).unwrap_or(Value::Null)),
        }
    }

    /// Read a robot-state notification straight from its line, for a reader of the 50 Hz stream:
    /// the same as parsing a [`Request`] and [`Request::as_state`], without the generic JSON value
    /// in between, which costs as much again and was a quarter of `autod`'s CPU on the board.
    /// None for any other line.
    pub fn parse_state(line: &str) -> Option<RobotState> {
        #[derive(Deserialize)]
        struct Frame<'a> {
            #[serde(borrow)]
            method: std::borrow::Cow<'a, str>,
            params: RobotState,
        }
        serde_json::from_str::<Frame>(line)
            .ok()
            .filter(|f| f.method == method::ROBOT_STATE)
            .map(|f| f.params)
    }

    /// Read a robot-state notification back.
    pub fn as_state(&self) -> Option<RobotState> {
        if self.method != method::ROBOT_STATE {
            return None;
        }
        serde_json::from_value(self.params.clone()?).ok()
    }

    /// A raw-pad notification: no `id`, so no response is expected.
    pub fn notify_pad_report(report: &PadReport) -> Self {
        Self {
            jsonrpc: JSONRPC_VERSION.to_owned(),
            id: None,
            method: method::PAD_REPORT.to_owned(),
            params: Some(serde_json::to_value(report).unwrap_or(Value::Null)),
        }
    }

    /// Read a raw-pad notification back.
    pub fn as_pad_report(&self) -> Option<PadReport> {
        if self.method != method::PAD_REPORT {
            return None;
        }
        serde_json::from_value(self.params.clone()?).ok()
    }

    /// A depth-frame notification: no `id`, so no response is expected.
    pub fn notify_tof_frame(frame: &TofFrame) -> Self {
        Self {
            jsonrpc: JSONRPC_VERSION.to_owned(),
            id: None,
            method: method::TOF_FRAME.to_owned(),
            params: Some(serde_json::to_value(frame).unwrap_or(Value::Null)),
        }
    }

    /// A map pose notification: no `id`.
    pub fn notify_map_state(state: &MapState) -> Self {
        Self {
            jsonrpc: JSONRPC_VERSION.to_owned(),
            id: None,
            method: method::MAP_STATE.to_owned(),
            params: Some(serde_json::to_value(state).unwrap_or(Value::Null)),
        }
    }

    /// Read a map pose notification back.
    pub fn as_map_state(&self) -> Option<MapState> {
        if self.method != method::MAP_STATE {
            return None;
        }
        serde_json::from_value(self.params.clone()?).ok()
    }

    /// Read a depth-frame notification back.
    pub fn as_tof_frame(&self) -> Option<TofFrame> {
        if self.method != method::TOF_FRAME {
            return None;
        }
        serde_json::from_value(self.params.clone()?).ok()
    }

    /// A head-IMU sample notification: no `id`.
    pub fn notify_head_imu_frame(frame: &HeadImuFrame) -> Self {
        Self {
            jsonrpc: JSONRPC_VERSION.to_owned(),
            id: None,
            method: method::HEAD_IMU_FRAME.to_owned(),
            params: Some(serde_json::to_value(frame).unwrap_or(Value::Null)),
        }
    }

    /// Read a head-IMU notification back.
    pub fn as_head_imu_frame(&self) -> Option<HeadImuFrame> {
        if self.method != method::HEAD_IMU_FRAME {
            return None;
        }
        serde_json::from_value(self.params.clone()?).ok()
    }

    /// A progress notification: no `id`, so no response is expected.
    pub fn notify_progress(progress: &Progress) -> Self {
        Self {
            jsonrpc: JSONRPC_VERSION.to_owned(),
            id: None,
            method: method::PROGRESS.to_owned(),
            params: Some(serde_json::to_value(progress).unwrap_or(Value::Null)),
        }
    }

    pub fn is_notification(&self) -> bool {
        self.id.is_none()
    }

    /// The typed call, or the error to answer with.
    pub fn as_call(&self) -> Result<Call, Error> {
        Call::parse(&self.method, self.params.as_ref())
    }

    /// The payload of a [`method::PROGRESS`] notification.
    pub fn as_progress(&self) -> Result<Progress, Error> {
        if self.method != method::PROGRESS {
            return Err(Error::new(
                code::METHOD_NOT_FOUND,
                format!("{:?} is not a progress notification", self.method),
            ));
        }
        serde_json::from_value(self.params.clone().unwrap_or(Value::Null))
            .map_err(|e| Error::new(code::INVALID_PARAMS, e.to_string()))
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Response {
    pub jsonrpc: String,
    /// `None` when the request could not be parsed well enough to recover an id.
    pub id: Option<Id>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub result: Option<Value>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub error: Option<Error>,
}

impl Response {
    /// A success response.
    ///
    /// A result that cannot be serialised becomes an [`code::INTERNAL_ERROR`] response:
    /// visibly wrong, rather than a silent `null` the client would read as an answer.
    pub fn ok(id: Option<Id>, result: &impl Serialize) -> Self {
        match serde_json::to_value(result) {
            Ok(value) => Self {
                jsonrpc: JSONRPC_VERSION.to_owned(),
                id,
                result: Some(value),
                error: None,
            },
            Err(e) => Self::err(id, Error::new(code::INTERNAL_ERROR, e.to_string())),
        }
    }

    pub fn err(id: Option<Id>, error: Error) -> Self {
        Self {
            jsonrpc: JSONRPC_VERSION.to_owned(),
            id,
            result: None,
            error: Some(error),
        }
    }

    pub fn result_as<T: for<'de> Deserialize<'de>>(&self) -> Result<T, serde_json::Error> {
        serde_json::from_value(self.result.clone().unwrap_or(Value::Null))
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Error {
    pub code: i32,
    /// Displayable in the app. Specific enough to diagnose from a support ticket.
    pub message: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub data: Option<Value>,
}

impl Error {
    pub fn new(code: i32, message: impl Into<String>) -> Self {
        Self {
            code,
            message: message.into(),
            data: None,
        }
    }
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "[{}] {}", self.code, self.message)
    }
}

impl std::error::Error for Error {}

// ── params ───────────────────────────────────────────────────────────────────

/// Name of a component as declared in `updater.toml` (`daemon`, `model`).
///
/// A string, not an enum: the engine is config-driven so one binary serves different
/// robots.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(transparent)]
pub struct ComponentId(pub String);

impl ComponentId {
    pub fn new(s: impl Into<String>) -> Self {
        Self(s.into())
    }

    pub fn as_str(&self) -> &str {
        &self.0
    }
}

impl std::fmt::Display for ComponentId {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl From<&str> for ComponentId {
    fn from(s: &str) -> Self {
        Self(s.to_owned())
    }
}

/// Every params type below denies unknown fields, and this is the one place that is worth saying
/// why rather than repeating it fourteen times.
///
/// `serde` ignores what it does not know, so without this a client from another release can send a
/// member that changes what a call *means* and be told nothing: v7's `ApplyOptions::from_dir` is the
/// worked example — a daemon that ignores it installs from its configured source while the operator
/// believes they are sideloading a directory. Refusing it names the member, on the one call that
/// cannot be served, which is what [`API_VERSION`]'s handshake gate was standing in for until it was
/// removed for firing on every other call too.
///
/// The robot-intent types (`MoveParams`, `HeadParams`, …) had it from the start; the updater and
/// config ones did not, because the gate was covering for them.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HelloParams {
    pub api_version: u32,
    /// Who is calling, for [`MoveState::source`]. A short stable name, `padd` or `autod`. (v60)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub client: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ComponentParams {
    pub component: ComponentId,
}

// ── intent parameters ────────────────────────────────────────────────────────
//
// **Units and frame, stated once so no consumer has to rediscover them.** Everything is
// radians and radians per second, in the robot's trunk frame, right-handed: `x` forward,
// `y` left, `z` up. Positive `vyaw` turns left.
//
// This paragraph is load-bearing. The prototype accumulated
// `--laser-track-yaw-sign`, `--laser-track-pitch-sign`, `--laser-fk-pitch-sign`,
// `--laser-fk-neck-sign` and `--imu-z-rotation-deg` precisely because the convention was
// never written down, so every new consumer determined it empirically and disagreed.
// Fixing it in the protocol deletes that entire category of flag.

/// Velocity twist. Continuous intent — see [`method::ROBOT_MOVE`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct MoveParams {
    /// Forward, m/s.
    pub vx: f64,
    /// Left, m/s.
    pub vy: f64,
    /// Yaw rate, rad/s, positive turns left.
    pub vyaw: f64,
}

/// Head joint targets, radians. Continuous intent — see [`method::ROBOT_HEAD`].
///
/// Joint-space rather than a gaze direction. Both forms are wanted eventually and both will
/// be exposed; this is the one the gamepad and calibration produce, and it is what the
/// policy's observation actually carries, so it is the one that exists first.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct HeadParams {
    pub neck_pitch: f64,
    pub head_pitch: f64,
    pub head_yaw: f64,
    pub head_roll: f64,
    /// How fast the head glides to this target: the per-tick EMA rate, 0..1, where 1 means
    /// "arrive at once". Absent means `[control] head_alpha`, the shared feel every other client
    /// gets.
    ///
    /// It exists for motion faster than that rate lets through. At 0.2 and 50 Hz, a 4.5 Hz feather
    /// shake arrives at about a third of its amplitude. It applies to this target only: the next
    /// `robot.head` without it goes back to the shared rate. Clamped to 0..1. (v60)
    #[serde(skip_serializing_if = "Option::is_none")]
    pub alpha: Option<f64>,
}

/// A point to look at, trunk frame, metres — see [`method::ROBOT_LOOK`]. The gaze form
/// [`HeadParams`]' doc promised: the daemon solves the IK against its own MJCF model, so a
/// client never has to know which way a positive head_yaw turns.
///
/// `neck_pitch` is posture, not aim — the IK holds it and aims around it. Defaults to 0.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct LookParams {
    /// Forward of the trunk origin.
    pub x: f64,
    /// Left of it.
    pub y: f64,
    /// Above it. NOTE: trunk frame, not floor — the floor is about 0.12 m below.
    pub z: f64,
    pub neck_pitch: f64,
}

/// Answer to [`Call::RobotLook`]: the joints the head was sent to.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LookResult {
    /// What was handed to the same path `robot.head` feeds — resend these to hold the gaze.
    pub head: HeadParams,
    /// The point is beyond the head's reach (travel limits, or the gimbal geometry near
    /// ±90° yaw); the joints are the closest gaze, not a lock.
    pub clamped: bool,
}

/// A voice-bank tag — what kind of sound, not which file: the robot picks a random
/// variant per play, which is what keeps the duck from sounding like a stuck recording.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SoundTag {
    /// Sharp honk.
    Alarm,
    /// Wake-up quack (sometimes a double "wak-wak").
    Greet,
    /// Rising question.
    Inquire,
    /// Low "tock" — the goodbye before power-off.
    Peck,
    /// The mouth-trigger quack. `robotctl quack` plays this.
    Chirp,
    /// Drowsy, breathy — the petting response.
    Coo,
    /// The held joy ride: start → loop while held → end.
    Wheee,
    /// A tiny cute retch and a bubble — letting go of what the beak held. (v63)
    Bwep,
}

impl SoundTag {
    /// The voice-bank directory name.
    pub fn as_str(&self) -> &'static str {
        match self {
            SoundTag::Alarm => "alarm",
            SoundTag::Greet => "greet",
            SoundTag::Inquire => "inquire",
            SoundTag::Peck => "peck",
            SoundTag::Chirp => "chirp",
            SoundTag::Coo => "coo",
            SoundTag::Wheee => "wheee",
            SoundTag::Bwep => "bwep",
        }
    }
}

/// See [`method::ROBOT_SOUND`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SoundParams {
    pub tag: SoundTag,
    /// Only meaningful for [`SoundTag::Wheee`]: `Some(true)` starts/keeps the ride,
    /// `Some(false)` releases it. The hold decays on its own if the trues stop arriving,
    /// so a client that dies mid-ride does not leave the robot going "wheee" forever.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hold: Option<bool>,
    /// As it comes out with something in the beak.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub muffled: bool,
}

/// What the flashlight shows: the seven colours its three on/off channels make.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FlashlightColor {
    #[default]
    White,
    Red,
    Green,
    Blue,
    Yellow,
    Cyan,
    Magenta,
}

impl FlashlightColor {
    /// Which of the red, green and blue channels are lit.
    pub fn channels(self) -> [bool; 3] {
        match self {
            FlashlightColor::White => [true, true, true],
            FlashlightColor::Red => [true, false, false],
            FlashlightColor::Green => [false, true, false],
            FlashlightColor::Blue => [false, false, true],
            FlashlightColor::Yellow => [true, true, false],
            FlashlightColor::Cyan => [false, true, true],
            FlashlightColor::Magenta => [true, false, true],
        }
    }
}

/// See [`method::ROBOT_FLASHLIGHT`]. Shaped like [`EnableParams`]: `toggle` wins over `on`, so a
/// button that does not know the light's state can still flip it.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct FlashlightParams {
    pub on: bool,
    pub toggle: bool,
    /// The colour it lights in. Ignored when the call switches it off.
    pub color: FlashlightColor,
    /// How bright, 0 to 1 of the LED's full brightness, clamped by the robot. Absent is full.
    /// Ignored when the call switches it off. (v62)
    #[serde(skip_serializing_if = "Option::is_none")]
    pub brightness: Option<f64>,
}

/// See [`method::ROBOT_THEREMIN`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ThereminParams {
    /// True picks the instrument up, false puts it down. Idempotent both ways: a client
    /// that cannot remember whether it already asked may simply ask again.
    pub active: bool,
}

/// Answer to [`Call::RobotTheremin`].
///
/// Refused only for what the robot can know at the door: no voice, no depth frames, the
/// feature switched off. Once accepted it plays immediately — there is no arming step — and
/// [`RobotState::theremin`] carries what it is doing, including what the sensor is saying
/// about each frame.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct ThereminResult {
    pub accepted: bool,
    /// Why not, when `accepted` is false.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
}

impl Default for ThereminResult {
    fn default() -> Self {
        Self {
            accepted: true,
            reason: None,
        }
    }
}

/// What the theremin is doing, in [`RobotState`].
///
/// Absent from the frame entirely while the instrument is down, which is the ordinary state
/// of a duck — so a client that never asks for a theremin never pays for one in its state
/// stream, and one built before this simply does not see the field.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ThereminState {
    /// Distance to the hand being played, metres. `None` when nothing is in the playable
    /// band — which is silence, not an error.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub hand_range_m: Option<f64>,
    /// The note being sounded, hertz. `None` when silent.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub note_hz: Option<f64>,
    /// How far open the mouth is being driven, 0..1 — the same number the pitch came from.
    pub mouth: f64,
    /// How many zones the hand covers. Zero while silent. The number that says whether a
    /// dropout was the hand leaving or the sensor blinking.
    pub zones: u32,
    /// This note is the held memory of a frame just gone, bridging a sensor dropout, rather
    /// than something measured now. Reported so a readout can show that rather than implying
    /// it still sees a hand.
    #[serde(default, skip_serializing_if = "not")]
    pub held: bool,
    /// What the sensor said about this frame, as a line: how many zones carry a status the
    /// robot believes, then the count per status code with a `*` on the believed ones — e.g.
    /// `12 usable · 255:40 4*:12 5*:8 1:4`.
    ///
    /// Diagnostic, and the one worth carrying on the wire: a theremin that stops working past
    /// 30 cm and a frame where status 4 covers half the grid are the same fact, but only the
    /// second says what to change. The first version of this feature accepted only ST's two
    /// "valid" codes and died at exactly that distance, invisibly, for want of this line.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sensor: Option<String>,
}

/// See [`method::ROBOT_LASER_TRACK`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LaserTrackParams {
    /// True switches tracking on, false off. Idempotent both ways.
    pub active: bool,
}

/// Answer to [`Call::RobotLaserTrack`].
///
/// Refused only for what the robot knows at the door — `[laser]` will not parse, say. Whether
/// `mediad` is answering is *not* a refusal: it may be restarting, and the tracker reconnects by
/// itself; [`LaserTrackState::camera`] says what it is waiting for.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct LaserTrackResult {
    pub accepted: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
}

impl Default for LaserTrackResult {
    fn default() -> Self {
        Self {
            accepted: true,
            reason: None,
        }
    }
}

/// See [`method::ROBOT_OBJECT`]. (v79)
///
/// **A lease, not a switch.** Each call says "keep estimating for `hold_ms` from now", and the
/// estimator — and the detector running on the NPU for it — stops by itself when nobody has asked
/// for that long. So a watcher that crashes leaves nothing running, and there is no "off" to
/// forget. Each call is the whole of what is asked: a member left out is its default, not "as it
/// was".
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ObjectAskParams {
    /// How long to keep estimating from now, milliseconds. Absent is 3000; at most 60000; `0`
    /// stops now.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub hold_ms: Option<u64>,
    /// What the head does meanwhile: `off` (nothing — absent means this), `track` (look at the
    /// object, and at the floor ahead while there is none) or `down` (a fixed look at the floor
    /// under the beak). A client's own head pose still wins, as over the follower's.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub head: Option<String>,
    /// Where the object really is, `[x, y]` metres in the grasp frame, when somebody has measured
    /// it: the estimate's error and the camera correction that would cancel it then come back in
    /// [`ObjectState`]. For measuring the estimator, not for using it.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub truth_m: Option<[f64; 2]>,
}

/// See [`method::ROBOT_RESERVE`]. (v88)
///
/// A lease, renewed while it is needed, so a client that crashes does not leave the duck standing
/// there. What the robot was playing at ends on the first call, not on each renewal.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReserveParams {
    /// Who, as a word for the journal and [`RobotState::reserved`]: `photo`.
    pub by: String,
    /// For how long from now, milliseconds: at most 60000, and `0` gives the robot back.
    pub hold_ms: u64,
}

/// The head modes [`ObjectAskParams::head`] takes.
pub const OBJECT_HEAD_MODES: &[&str] = &["off", "track", "down"];

/// Where the object on the floor is, in [`RobotState::object`]. Absent while nobody is asking
/// ([`method::ROBOT_OBJECT`]). (v79)
///
/// **The frame is the grasp's**: origin at the trunk origin, x along the trunk's heading, y to
/// the left, gravity-aligned (the trunk's yaw only — its pitch and roll are not in it), metres,
/// the object on the floor. It is the frame `robot.do`'s `command` takes for the grasp skill, so
/// `target_m` is `[command[0], command[1]]`.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ObjectState {
    /// The camera side, as a line — `looking at 8 Hz`, or why it is not: `mediad` not answering,
    /// the `object` model not installed. The first thing to read when nothing is ever seen.
    pub camera: String,
    /// The head mode asked for: `off`, `track` or `down`.
    pub head: String,
    /// The head is this estimator's this tick — false while a client's own head pose has it.
    #[serde(default, skip_serializing_if = "not")]
    pub looking: bool,
    /// The centre of the object's footprint on the floor, `[x, y]` in the grasp frame, metres:
    /// the filtered estimate, carried by odometry while the object is out of the picture. Absent
    /// with nothing seen or remembered.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub target_m: Option<[f64; 2]>,
    /// One standard deviation of `target_m` along its worse axis, metres — what the geometry
    /// says of the looks that made it (it grows with range, towards the picture's edge, on a
    /// clipped box, and with the distance walked since the object was last seen). A figure to
    /// compare against the grasp's tolerance, not a measured error.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sigma_m: Option<f64>,
    /// How long since the object was last seen, milliseconds.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub age_ms: Option<u64>,
    /// The newest look found it. False while it is remembered only.
    #[serde(default, skip_serializing_if = "not")]
    pub seen: bool,
    /// `target_m` is inside the range a grasp may be asked in (`grasp_x_m`, `grasp_y_m`): the
    /// one the fetch's grasp skill declares when it declares one (v80), and otherwise the range
    /// the grasp was trained on.
    #[serde(default, skip_serializing_if = "not")]
    pub in_range: bool,
    /// The range `in_range` is judged against: x from/to and y from/to, metres.
    pub grasp_x_m: [f64; 2],
    pub grasp_y_m: [f64; 2],
    /// Its box touched an edge of the picture at the last sighting: part of the object was out
    /// of frame, so the box centre is not the object's.
    #[serde(default, skip_serializing_if = "not")]
    pub clipped: bool,
    /// The detector's confidence at the last sighting.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub score: Option<f32>,
    /// How many `object` boxes the newest look found. More than one: the estimate follows the
    /// one nearest to where it already was.
    pub boxes: u32,
    /// How many looks have gone into the estimate since it locked on.
    pub looks: u32,
    /// Where the estimate is in the picture now — the floor point seen through the head as it
    /// is this tick — as fractions of the upright picture's width and height, for an overlay.
    /// Absent when it is out of the picture.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub px: Option<[f64; 2]>,
    /// The same estimate in the contact odometry's world frame, `[x, y]` metres — the frame of
    /// [`RobotState::odom`] and of a footstep goal given with `odom` — so that a walk can be
    /// aimed at it. It does not move as the robot does; `sigma_m` and `age_ms` are its
    /// uncertainty and age too.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub odom_m: Option<[f64; 2]>,
    /// Which way a long object lies, as a grasp is told it: the angle of its long axis in the
    /// grasp frame, from the robot's lateral (y) axis, counter-clockwise seen from above,
    /// radians in [-π/2, π/2) — 0 across the beak, ±π/2 pointing straight ahead. Absent for a
    /// compact object (`elongation` under `[object] long_min`) and before a shape is seen. (v83)
    #[serde(skip_serializing_if = "Option::is_none")]
    pub angle: Option<f64>,
    /// The same axis in the odometry's world: its direction from the world's x axis, radians in
    /// [0, π). It does not turn as the robot does. Absent as `angle` is. (v83)
    #[serde(skip_serializing_if = "Option::is_none")]
    pub axis_odom: Option<f64>,
    /// How long the object is for its width, on the floor: 1 for a cube or a coin. Smoothed
    /// over the sightings like the place. Absent before a shape is seen. (v83)
    #[serde(skip_serializing_if = "Option::is_none")]
    pub elongation: Option<f64>,
    /// `[length, width]` of the object on the floor, metres, along its long axis and across
    /// it. (v83)
    #[serde(skip_serializing_if = "Option::is_none")]
    pub extent_m: Option<[f64; 2]>,
    /// Its colour in a word ([`SeenObject::colour`]), the one most of the recent looks said, and
    /// absent while none says one more than half the time. (v89)
    #[serde(skip_serializing_if = "Option::is_none")]
    pub colour: Option<String>,
    /// Something to measure from: `[x of the front of the toes, y of the midline between the
    /// feet]` in the grasp frame, metres, from the leg joints as they are now. The trunk origin
    /// is inside the robot; the toes are where a tape measure can start.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub toes_m: Option<[f64; 2]>,
    /// [`ObjectAskParams::truth_m`], echoed.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub truth_m: Option<[f64; 2]>,
    /// `target_m` minus `truth_m`, metres.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub error_m: Option<[f64; 2]>,
    /// The `[object] camera_yaw_deg` and `camera_pitch_deg` that would have put the last looks
    /// on `truth_m` — the values to write, not an amount to add. Smoothed over a few looks.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub suggest_deg: Option<[f64; 2]>,
}

/// See [`method::ROBOT_FETCH`]. (v80)
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct FetchParams {
    /// End the fetch now instead of starting one. Always accepted; with none running it does
    /// nothing.
    #[serde(skip_serializing_if = "not")]
    pub stop: bool,
}

/// The phases [`FetchState::phase`] takes, in the order a fetch that works goes through them.
/// The last three are endings.
pub const FETCH_PHASES: &[&str] = &[
    "finding",
    "approaching",
    "placing",
    "settling",
    "looking",
    "readying",
    "grasping",
    "checking",
    "held",
    "failed",
    "aborted",
];

/// What the fetch is doing, in [`RobotState::fetch`]. Present while one runs and for a few
/// seconds after it ends, absent otherwise. (v80)
///
/// Places are metres. `_m` pairs in the **grasp frame** are `[x ahead, y left]` of the trunk
/// origin, in the robot's heading frame — [`ObjectState::target_m`]'s frame, and the frame of the
/// grasp skill's `command`. Places in the odometry's world are [`RobotState::odom`]'s frame, the
/// one [`FootstepsState`] draws in.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct FetchState {
    /// One of [`FETCH_PHASES`].
    pub phase: String,
    /// False once it has ended: `phase` is then how (`held`, `failed`, `aborted`).
    #[serde(skip_serializing_if = "not")]
    pub running: bool,
    /// What the current phase is waiting for or doing, in a few words — `turning to look
    /// behind`, `head down`, `correction 2 of 3`.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub detail: String,
    /// The try this is, from 1, and how many it may take.
    pub tries: u32,
    pub max_tries: u32,
    /// Why the last try failed, or why the fetch was aborted. Kept while the next try runs.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
    /// The grasp skill it triggers.
    pub skill: String,
    /// Where it wants the object when it triggers the grasp: `[fetch] aim_x_m`, `aim_y_m`.
    pub aim_m: [f64; 2],
    /// The box the object must be in for the grasp to be triggered, `[x from, x to]` and
    /// `[y from, y to]` in the grasp frame: `[fetch] accept_x_m` / `accept_y_m` round the aim,
    /// cut to the range the skill declares.
    pub box_x_m: [f64; 2],
    pub box_y_m: [f64; 2],
    /// The range the grasp skill declares for its command, the same way. Nothing outside it is
    /// ever sent.
    pub range_x_m: [f64; 2],
    pub range_y_m: [f64; 2],
    /// The footstep goal last sent: the stance centre's pose `[x, y, yaw]` in the odometry's
    /// world (m, m, rad).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub goal: Option<[f64; 3]>,
    /// The four corners of the acceptance box as it will lie on the floor once the robot stands
    /// on `goal`, in the odometry's world — for drawing it where the walk is drawn. While the
    /// robot is not walking, the box as it lies now.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub box_odom: Option<[[f64; 2]; 4]>,
    /// The object, in the odometry's world, as last known to the fetch.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub object_odom: Option<[f64; 2]>,
    /// The position the grasp was given on this try: its `command`'s x and y.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub command_m: Option<[f64; 2]>,
    /// Footstep walks started on this try, and how many of them were corrections after a last
    /// look that found the object outside the box.
    pub walks: u32,
    pub corrections: u32,
    /// The beak's opening measured after the grasp, degrees — what `held` is decided from.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mouth_deg: Option<f64>,
    /// Which walk has the robot now: `velstand` (the walking policy, steered by `twist`) or
    /// `footsteps` (a footstep goal). Empty while it stands. (v81)
    #[serde(skip_serializing_if = "String::is_empty")]
    pub gait: String,
    /// The twist the fetch is sending the walking policy, `[vx m/s, vy m/s, yaw rad/s]`, while
    /// `gait` is `velstand`. (v81)
    #[serde(skip_serializing_if = "Option::is_none")]
    pub twist: Option<[f64; 3]>,
    /// The footstep plan that twist was read off, as the stance centre after each planned
    /// step, in the odometry's world; and the point on it the twist aims at. (v81)
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub path: Vec<[f64; 2]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lookahead: Option<[f64; 2]>,
    /// The two soles, left then right, `[x, y, yaw]` in the odometry's world — so the floor can
    /// be drawn while no footstep walk is publishing them. (v81)
    #[serde(skip_serializing_if = "Option::is_none")]
    pub soles: Option<[[f64; 3]; 2]>,
    /// How long and how far this try has walked on the walking policy, seconds and metres. (v81)
    pub drive_s: f64,
    pub drive_m: f64,
    /// The object's shape on the floor as the fetch last knew it: `[direction of its long axis
    /// in the odometry's world (rad), length, width]`, metres — a rectangle round
    /// `object_odom`, for drawing. Absent until a shape is seen. (v83)
    #[serde(skip_serializing_if = "Option::is_none")]
    pub object_shape: Option<[f64; 3]>,
    /// The object is long enough for its direction to choose where the robot stands. (v83)
    #[serde(skip_serializing_if = "not")]
    pub long: bool,
    /// The angle the grasp was given on this try, its `command`'s third slot: [`ObjectState::angle`]
    /// when the skill declares a range for it, 0 otherwise. (v83)
    #[serde(skip_serializing_if = "Option::is_none")]
    pub command_angle: Option<f64>,
    /// What the feet are kept off: `[x, y, radius]` in the odometry's world, the disc the
    /// footstep planner is given as its obstacle. (v83)
    #[serde(skip_serializing_if = "Option::is_none")]
    pub keep_out: Option<[f64; 3]>,
    /// Where the walk goes first when the straight way to `goal` would cross the object: a
    /// stance pose `[x, y, yaw]` in the odometry's world. (v83)
    #[serde(skip_serializing_if = "Option::is_none")]
    pub via: Option<[f64; 3]>,
    /// Seconds since the fetch started.
    pub elapsed_s: f64,
}

/// See [`method::NFC_WRITE`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NfcWriteParams {
    /// What the tag will read: `walk_mode`, `microduck_gamepad_pairing`, any text.
    pub text: String,
    /// How long to wait for a tag, in seconds. Absent: [`NfcWriteParams::DEFAULT_TIMEOUT_S`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub timeout_s: Option<u32>,
}

impl NfcWriteParams {
    pub const DEFAULT_TIMEOUT_S: u32 = 20;
    /// The longest wait asked for that is honoured; more is cut to this.
    pub const MAX_TIMEOUT_S: u32 = 120;

    /// The wait this asks for, defaulted and capped.
    pub fn timeout(&self) -> std::time::Duration {
        let s = self
            .timeout_s
            .unwrap_or(Self::DEFAULT_TIMEOUT_S)
            .clamp(1, Self::MAX_TIMEOUT_S);
        std::time::Duration::from_secs(u64::from(s))
    }
}

/// See [`method::NFC_READ`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NfcReadParams {
    /// How long to wait for a tag, in seconds. Absent: [`NfcWriteParams::DEFAULT_TIMEOUT_S`],
    /// capped as a write's is.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub timeout_s: Option<u32>,
}

impl NfcReadParams {
    /// The wait this asks for, defaulted and capped as [`NfcWriteParams::timeout`] is.
    pub fn timeout(&self) -> std::time::Duration {
        NfcWriteParams {
            text: String::new(),
            timeout_s: self.timeout_s,
        }
        .timeout()
    }
}

/// See [`method::NFC_HOLD`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NfcHoldParams {
    /// True holds, or pushes the end of a hold already running out to `ttl_s` from now; false
    /// ends it at once.
    pub on: bool,
    /// How long the hold lasts, in seconds. Absent: [`NfcHoldParams::DEFAULT_TTL_S`]; more than
    /// [`NfcHoldParams::MAX_TTL_S`] is cut to it. Ignored with `on: false`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ttl_s: Option<u32>,
}

impl NfcHoldParams {
    pub const DEFAULT_TTL_S: u32 = 30;
    /// The longest hold honoured: a client that wants longer says `on: true` again.
    pub const MAX_TTL_S: u32 = 60;

    /// How long this hold lasts, defaulted and capped.
    pub fn ttl(&self) -> std::time::Duration {
        let s = self
            .ttl_s
            .unwrap_or(Self::DEFAULT_TTL_S)
            .clamp(1, Self::MAX_TTL_S);
        std::time::Duration::from_secs(u64::from(s))
    }
}

/// Answer to [`Call::NfcRead`]: what the tag touched holds, or why nothing was read.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct NfcReadResult {
    /// A tag was touched and its memory read. True for a blank tag too, with no records.
    pub read: bool,
    /// The tag's UID, `04:a1:…`, when one was touched.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub uid: Option<String>,
    /// The NDEF message's text and URI records, in order. Records of any other type are left out.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub records: Vec<NfcRecord>,
    /// Why nothing was read — no tag in time, a MIFARE Classic — or, with `read`, why the memory
    /// holds no NDEF message: a blank tag, one lifted during a write.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
}

/// Answer to [`Call::PhotoList`]: every photo kept, newest first.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct PhotoListResult {
    pub photos: Vec<Photo>,
}

/// One photo the photo sequence kept.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Photo {
    /// The file's name without `.jpg`: the robot's local time it was taken at,
    /// `2026-11-11_14-03-27`, with `-2`, `-3`, … for a second one in the same second. What
    /// [`Call::PhotoGet`] and [`Call::PhotoDelete`] name it by, and what a phone keeps it under.
    pub name: String,
    /// The picture's size in bytes, which is what reading it to the end takes.
    pub bytes: u64,
    /// When it was written, in seconds since the epoch: the file's modification time. A robot
    /// that had no clock yet when it took the photo says so with a time in 1970, and the name has
    /// the same wrong time in it.
    pub taken_s: u64,
    /// Who took it, when it was not a person: `duck` for one the duck on its own took
    /// ([`method::PHOTO_SNAP`]). (v90)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub by: Option<String>,
}

/// See [`method::PHOTO_SNAP`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct PhotoSnapParams {
    /// What caught the duck's eye, for the journal: `a duck`, `somebody it had not seen`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub why: Option<String>,
}

/// See [`method::PHOTO_GET`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PhotoGetParams {
    /// A [`Photo::name`] from [`Call::PhotoList`]. Anything that is not one — a path, a `..` — is
    /// refused rather than looked for.
    pub name: String,
    /// The small preview rather than the picture: a JPEG [`PhotoGetParams::PREVIEW_SIDE`] pixels
    /// on its longer side, about a single chunk. Made on first asking and kept beside the photo.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub preview: bool,
    /// Where to start, in bytes.
    #[serde(default, skip_serializing_if = "is_zero_u64")]
    pub offset: u64,
    /// How many bytes, at most. Absent, or more than [`PhotoGetParams::MAX_LEN`], is that.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub len: Option<u32>,
}

fn is_zero_u64(n: &u64) -> bool {
    *n == 0
}

impl PhotoGetParams {
    /// The most one call answers with. 16 KiB is about 22 KB of base64, well inside a BLE reply
    /// line (`duck_ble::framing::MAX_REPLY_LINE`, 64 KiB) and a second or so on the air at a
    /// phone's MTU, so a long download stays a series of short answers that each say how far it
    /// got.
    pub const MAX_LEN: u32 = 16 * 1024;
    /// The preview's longer side, in pixels: a grid tile on a phone at 3x.
    pub const PREVIEW_SIDE: u32 = 360;

    /// The length this asks for, defaulted and capped.
    pub fn chunk_len(&self) -> u32 {
        self.len.unwrap_or(Self::MAX_LEN).clamp(1, Self::MAX_LEN)
    }
}

/// Answer to [`Call::PhotoGet`]: one chunk of the file, and how big the whole of it is.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PhotoChunk {
    pub name: String,
    /// The whole file's size — the picture's, or the preview's — so a reader knows when it is
    /// done and how far along it is.
    pub total: u64,
    /// Where this chunk starts, as asked.
    pub offset: u64,
    /// The bytes, base64 (standard alphabet, padded). Empty at or past the end.
    pub data: String,
}

/// See [`method::PHOTO_DELETE`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PhotoDeleteParams {
    /// A [`Photo::name`]; refused as [`PhotoGetParams::name`] is.
    pub name: String,
}

/// Answer to [`Call::PhotoDelete`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct PhotoDeleteResult {
    /// False when there was no such photo — already deleted, say — which is not an error.
    pub deleted: bool,
}

/// One NDEF record on a tag, as a person wrote it: `{"type": "text", "value": "walk_mode"}`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "type", content = "value", rename_all = "lowercase")]
pub enum NfcRecord {
    Text(String),
    Uri(String),
}

/// Answer to [`Call::NfcWrite`]: the tag was written and read back, or why not.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct NfcWriteResult {
    pub written: bool,
    /// The tag's UID, `04:a1:…`, when one was touched.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub uid: Option<String>,
    /// Why nothing was written: no tag in time, a tag that is not an NTAG, a text too long.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
}

/// What laser tracking is doing, in [`RobotState`]. Absent while tracking is off.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct LaserTrackState {
    /// The camera side, as a line: `looking at 1–15 Hz`, or why it is not — `mediad` not answering,
    /// no camera geometry. The first thing to read when nothing happens.
    pub camera: String,
    /// The newest look's answer from `mediad`, if there has been one.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub dot: Option<LaserDot>,
    /// Where the dot is on the floor, in the robot's own heading frame (+x ahead, +y left),
    /// metres — the last sighting, carried by odometry while it is remembered. `None` when there
    /// is nothing to follow.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub target_m: Option<[f64; 2]>,
    /// How long since the dot was last seen, milliseconds. `None` before the first sighting.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub age_ms: Option<u64>,
    /// The head is following the dot this tick.
    #[serde(default, skip_serializing_if = "not")]
    pub head: bool,
    /// The legs are following the dot this tick — false while a client stick is deflected, the
    /// policy is not driving, or the robot has parked on the dot.
    #[serde(default, skip_serializing_if = "not")]
    pub walk: bool,
    /// The velocity tracking asked for this tick, `[vx, vy, vyaw]` — before the loop's own
    /// smoothing and limits.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub twist: Option<[f64; 3]>,
}

/// [`method::MEDIA_LASER`]'s params: what counts as a laser dot, and how often to look.
///
/// Thresholds are in the camera's own YUV (BT.601, 0–255; chroma 128 is grey). The stream runs
/// at its normal auto-exposure — nothing here touches the sensor — so a dot is a **saturated core
/// with a red halo**: the core clips to white, and the red is in a ring a few pixels wide around
/// it, often darker than the floor. A dot is a small core whose halo is red on every side and
/// redder than what surrounds it; `mediad/src/laser.rs` says why each of those is there.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct LaserDetectParams {
    /// Luma a core pixel must reach — saturated, or nearly.
    pub core_y: u8,
    /// Fewest sampled pixels in a core: fewer is a glint, not a dot.
    pub core_min: u32,
    /// Most sampled pixels in a core: more is a lamp, a window or a white wall.
    pub core_max: u32,
    /// Red chroma (Cr / V) a halo pixel must reach to count as red.
    pub v_min: u8,
    /// Blue chroma (Cb / U) a halo pixel must stay at or under to count as red — not pink.
    pub u_max: u8,
    /// Share of the halo that must be red, 0–1.
    pub min_red: f64,
    /// How much redder the halo must be than the ring beyond it: median V against median V. A
    /// glint on something red is red all round; a dot is red only near itself.
    pub min_contrast: u8,
    /// Looks per second with no dot in sight.
    pub search_hz: f64,
    /// Looks per second while a dot is being seen, and for a second after.
    pub track_hz: f64,
}

impl Default for LaserDetectParams {
    fn default() -> Self {
        // Set from 125 frames on a face-board-v1 (#633): dots from 0.3 to about 1 m on a wood
        // floor, the room without one, and decoys — red packaging, red and pink print, colour
        // fringes on a white shelf edge. No decoy had red on all four sides of a core of three or
        // more; every dot that was not a motion streak did, with a red share of at least 0.26 and
        // a contrast of at least 13.
        Self {
            core_y: 245,
            core_min: 3,
            core_max: 400,
            v_min: 160,
            u_max: 135,
            min_red: 0.2,
            min_contrast: 8,
            // Measured on a face-board-v1: 3 Hz cost 3.4% of a core in mediad, and each look costs
            // the same, so 1 Hz is about a third of that — for half a second's wait, on average,
            // before a dot is first noticed. Tracking itself is unaffected.
            search_hz: 1.0,
            track_hz: 15.0,
        }
    }
}

/// One look's answer, the params of [`method::MEDIA_LASER_DOT`].
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct LaserDot {
    /// A dot passed every test. False is still a message: the tracker needs to hear it.
    pub seen: bool,
    /// The dot's direction as a cv2 camera ray `[x, y, 1]` (+x right, +y down, +z out of the
    /// lens) of the camera **upright** — the board's mount turn and the lens's intrinsics already
    /// undone, so a consumer needs nothing but the head FK. Present when `seen`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ray: Option<[f64; 2]>,
    /// Where the dot is in the upright picture, pixels, for a readout. Present when `seen`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub px: Option<[f64; 2]>,
    /// The upright picture's size, `[width, height]` — what `px` and `candidate_px` are in, so a
    /// display can scale them without knowing the camera or its mount.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub frame: Option<[u32; 2]>,
    /// Where the best rejected candidate sat, in the upright picture's pixels — what an overlay
    /// draws to show a near miss. Absent when a dot passed.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub candidate_px: Option<[f64; 2]>,
    /// Sampled pixels in the dot's core (or the candidate's), or 0.
    pub pixels: u32,
    /// The halo's median colour, `[Y, U, V]`, of the dot or of the best candidate — reported
    /// **whether or not it passed**, because it is what `v_min` and `u_max` are set against.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub peak_yuv: Option<[u8; 3]>,
    /// Share of the halo that was red, 0–1, of the dot or of the best candidate. Since v72.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub red: Option<f64>,
    /// Median V of the halo minus median V of the ring beyond it. Since v72.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub contrast: Option<i32>,
    /// Why the best candidate was rejected, when there was one and it was: `"not red enough"`,
    /// `"no contrast"`, `"red on n sides"`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rejected: Option<String>,
    /// The rate this look was taken at, looks per second.
    pub hz: f64,
    /// Scan time for this look, milliseconds.
    pub took_ms: f64,
}

/// See [`method::ROBOT_SOCCER`].
///
/// | `active` | `autonomous` | |
/// |---|---|---|
/// | `false` | either | soccer mode off, and autonomous with it |
/// | `true` | `false` | soccer mode, driven by hand: the bumpers kick |
/// | `true` | `true` | autonomous soccer: find the ball, walk to it, kick it |
///
/// `autonomous` defaults to false, so `{"active": true}` is what an NFC tag sends.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SoccerParams {
    pub active: bool,
    #[serde(default)]
    pub autonomous: bool,
}

/// See [`method::ROBOT_AUTONOMOUS`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AutonomyParams {
    pub active: bool,
}

/// What soccer mode is doing, in [`RobotState`]. Absent while soccer mode is off.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SoccerState {
    /// Autonomous soccer is on. False is soccer mode driven by hand, and then nothing below is
    /// filled in: the camera is not being looked at.
    pub autonomous: bool,
    /// What autonomous soccer is doing, as a word: `manual`, `searching`, `approaching`,
    /// `lining up`, `kicking`, `waiting for the policy`.
    pub phase: String,
    /// The camera side, as a line — `looking at 3 Hz`, or why it is not. The first thing to read
    /// when nothing happens.
    pub camera: String,
    /// The newest look's answer from `mediad`, if there has been one.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ball: Option<BallSeen>,
    /// Where the ball is on the floor in the robot's own heading frame (+x ahead, +y left),
    /// metres — the last sighting, carried by odometry while it is remembered.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub target_m: Option<[f64; 2]>,
    /// The ball's distance from its apparent size alone, metres — a cross-check on `target_m`,
    /// which comes from the floor. Two numbers that disagree say `[soccer] floor_offset_m` or the
    /// camera calibration is off.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub size_range_m: Option<f64>,
    /// How long since the ball was last seen, milliseconds.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub age_ms: Option<u64>,
    /// How far the ball is from the kick spot, `[x, y]` metres (+x: still ahead of it, +y: to
    /// the left of it), while lining up. What to read when the robot stands at the ball and does
    /// not kick.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub spot_m: Option<[f64; 2]>,
    /// The foot the robot is lining up to kick with, `left` or `right`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub foot: Option<String>,
    /// Kicks started since autonomous soccer was switched on.
    pub kicks: u32,
    /// The head is following the ball this tick.
    #[serde(default, skip_serializing_if = "not")]
    pub head: bool,
    /// The legs are autonomous soccer's this tick — false while a client stick is deflected.
    #[serde(default, skip_serializing_if = "not")]
    pub walk: bool,
    /// The velocity asked for this tick, `[vx, vy, vyaw]`, before the loop's smoothing.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub twist: Option<[f64; 3]>,
}

/// [`method::MEDIA_BALL`]'s params: what counts as the ball, and how often to look.
///
/// Colour is in the camera's own YUV (BT.601, 0–255; chroma 128 is grey). Purple is the one
/// colour with **both** chromas above grey — blue has V below, red and skin have U below — so a
/// ball pixel is one whose U and V both reach their minimums. The shape gates reject a purple
/// thing that is not round.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct BallDetectParams {
    /// Blue chroma (Cb / U) a ball pixel must reach.
    pub u_min: u8,
    /// Red chroma (Cr / V) a ball pixel must reach.
    pub v_min: u8,
    /// Luma a ball pixel must reach — below it, chroma is sensor noise.
    pub y_min: u8,
    /// Fewest grid cells (one per 4×4 pixels) that make a ball.
    pub min_cells: u32,
    /// How much of its bounding box the blob must fill. A disc fills π/4 ≈ 0.79.
    pub min_fill: f64,
    /// Longest side over shortest side of the blob's box, for a blob clear of the frame's edge.
    pub max_aspect: f64,
    /// Looks per second with no ball in sight.
    pub search_hz: f64,
    /// Looks per second while the ball is seen, and for a second after.
    pub track_hz: f64,
}

impl Default for BallDetectParams {
    fn default() -> Self {
        Self {
            u_min: 145,
            v_min: 134,
            y_min: 20,
            min_cells: 6,
            min_fill: 0.45,
            max_aspect: 1.8,
            search_hz: 5.0,
            track_hz: 15.0,
        }
    }
}

/// One look's answer, the params of [`method::MEDIA_BALL_SEEN`].
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct BallSeen {
    /// A ball passed every gate. False is still a message: the tracker needs to hear it.
    pub seen: bool,
    /// The ball centre's direction as a cv2 ray `[x, y, 1]` of the camera **upright** — mount and
    /// intrinsics undone, as [`LaserDot::ray`]. Present when `seen`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ray: Option<[f64; 2]>,
    /// The ball's apparent diameter in the same normalised units as `ray` — so its distance is
    /// about the ball's diameter over this. Present when `seen`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub width: Option<f64>,
    /// The ball's centre in the upright picture, pixels. Present when `seen`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub px: Option<[f64; 2]>,
    /// The ball's radius in pixels, for an overlay. Present when `seen`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub radius_px: Option<f64>,
    /// The upright picture's size, `[width, height]`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub frame: Option<[u32; 2]>,
    /// Where the biggest purple blob sat when it was rejected, upright pixels.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub candidate_px: Option<[f64; 2]>,
    /// Grid cells in the ball, or in the rejected blob.
    pub cells: u32,
    /// The most purple sample in the frame, `[Y, U, V]`, **whether or not it passed** — hold the
    /// ball up, read this, set the thresholds a little below it.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub peak_yuv: Option<[u8; 3]>,
    /// Why the biggest blob was rejected: `"too small"`, `"not round"`, `"not filled"`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rejected: Option<String>,
    /// The rate this look was taken at, looks per second.
    pub hz: f64,
    /// Scan time for this look, milliseconds.
    pub took_ms: f64,
}

/// [`method::MEDIA_DETECT`]'s params: which detectors, and how often to look. (v71)
///
/// What counts as a detection — each model's confidence threshold — is not here: it belongs to
/// the model, and `mediad` reads it from that detector's own section (`[duck_detector]`,
/// `[person_detector]`), the one place it is tuned.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct DetectParams {
    /// Detector names, as `robotd_params::DETECTORS` has them. Every one runs on every look.
    pub detectors: Vec<String>,
    /// Looks per second with nothing in sight.
    pub search_hz: f64,
    /// Looks per second while something is seen, and for a second after.
    pub track_hz: f64,
}

impl Default for DetectParams {
    fn default() -> Self {
        Self {
            detectors: vec!["duck".to_owned()],
            search_hz: 2.0,
            track_hz: 8.0,
        }
    }
}

/// One thing a detector found, in [`ObjectsSeen`]. (v71)
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SeenObject {
    /// Which detector found it: `duck`, `person`, `object`, `hand`.
    pub label: String,
    /// The model's confidence, against that detector's own threshold.
    pub score: f32,
    /// The box in the upright picture, pixels: `[x0, y0, x1, y1]`.
    pub box_px: [f64; 4],
    /// The box centre's direction as a cv2 ray `[x, y, 1]` of the camera upright — mount and
    /// intrinsics undone, as [`LaserDot::ray`].
    pub ray: [f64; 2],
    /// The middle of the box's bottom edge, the same way: where a thing standing on the floor
    /// touches it, so the ray a follower projects onto the floor for a distance.
    pub foot_ray: [f64; 2],
    /// The middles of the box's four edges, the same way: left, top, right, bottom. What a
    /// consumer placing a small thing on the floor uses instead of `ray` — the centre of a box
    /// is its middle in bent pixels, not on the floor. Absent from a `mediad` predating it. (v79)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub edge_rays: Option<[[f64; 2]; 4]>,
    /// The thing inside the box, from its pixels (`uyvy::shape`): the two ends of its long axis
    /// and then the two ends of its short one, as rays like the others. Only for the `object`
    /// detector, and absent when nothing in the box stands out from the floor round it. (v83)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub axis_rays: Option<[[f64; 2]; 4]>,
    /// The thing's own colour in a word, from the same pixels as `axis_rays` and present with them:
    /// `red`, `orange`, `brown`, `yellow`, `green`, `blue`, `purple`, `pink`, `white`, `grey` or
    /// `black` (`uyvy::shape::colour_name`). (v89)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub colour: Option<String>,
    /// The box's bottom edge is at the bottom of the picture: the foot is below the frame, so
    /// it is *nearer* than `foot_ray` lands, never farther.
    #[serde(default, skip_serializing_if = "not")]
    pub clipped: bool,
    /// For a `hand`: what the landmarks say. Absent for every other detector. (v93)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hand: Option<SeenHand>,
}

/// A hand's landmarks, in [`SeenObject::hand`]. (v93)
///
/// Its object's `box_px` is the box round the landmarks, `ray` the middle of the palm (between the
/// wrist and the middle finger's root), `foot_ray` the wrist; `score` is the palm detector's.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SeenHand {
    /// What the fingers make: `open` (all four out — a palm held out, a wave), `point` (the index
    /// alone), `thumb_up`, `thumb_down`, `fist`, `circle` (thumb and index in a ring, the others out;
    /// v94), `gun` (index and middle out together pointing down the picture, the thumb up), `bang` (the
    /// same with the thumb dropped; both v95), or `other`. 2D, from straight and curled fingers (`duck_detect::hands::Pose`).
    pub pose: String,
    /// The landmark model's belief that there is a hand, 0..1.
    pub presence: f32,
    /// The 21 landmarks, MediaPipe's order (wrist, then thumb, index, middle, ring, little from
    /// root to tip), each as a ray like [`SeenObject::ray`]. The palm's angular size — wrist to
    /// middle root — is how near it is: a palm is about 9 cm.
    pub rays: Vec<[f64; 2]>,
    /// Wrist to middle root, upright pixels: the palm's size in the picture.
    pub palm_px: f64,
    /// The same 21 landmarks in the upright picture's pixels, for drawing on it.
    pub points_px: Vec<[f64; 2]>,
}

/// One look's answer, the params of [`method::MEDIA_DETECTED`]. (v71)
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ObjectsSeen {
    /// Everything every requested detector found this look, best first within each.
    pub objects: Vec<SeenObject>,
    /// The upright picture's size, `[width, height]`.
    pub frame: [u32; 2],
    /// Requested detectors that are not running, each with why — a model not installed, a
    /// name this `mediad` does not know. The first line to read when nothing is ever seen.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub missing: Vec<String>,
    /// The rate this look was taken at, looks per second.
    pub hz: f64,
    /// Inference for this look, every detector together, milliseconds.
    pub took_ms: f64,
}

/// [`method::MEDIA_MOTION`]'s params. (v79)
///
/// The picture is judged on a coarse grid, about 80 cells across whatever the resolution, each
/// cell its mean brightness, compared with the cells around the same place one look earlier —
/// after sliding the earlier look by the whole picture's own shift and taking out the whole
/// picture's change of brightness, so a head drifting or the exposure settling is not motion.
/// `mediad/src/motion.rs` says how a slide of less than a cell is told from motion. One pass over
/// the frame's luma a look: cheap enough to run beside everything else on the board's CPU.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct MotionDetectParams {
    /// Looks per second with nothing moving.
    pub search_hz: f64,
    /// Looks per second while something moves, and for a second after.
    pub track_hz: f64,
    /// A cell has changed when its brightness moved by this much, 0–255, beyond the picture's.
    pub min_change: u8,
    /// A region is this many changed cells at least.
    pub min_cells: u32,
    /// More of the picture than this changed, as a fraction: the camera moved, or the light did,
    /// and nothing is reported.
    pub max_changed: f64,
}

impl Default for MotionDetectParams {
    fn default() -> Self {
        Self {
            search_hz: 5.0,
            track_hz: 5.0,
            min_change: 24,
            min_cells: 6,
            max_changed: 0.3,
        }
    }
}

/// One region that changed, in [`MotionSeen`]. (v79)
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Moved {
    /// The region's centre as a cv2 ray `[x, y, 1]` of the camera upright, as [`SeenObject::ray`].
    pub ray: [f64; 2],
    /// Its box in the upright picture, pixels: `[x0, y0, x1, y1]`.
    pub box_px: [f64; 4],
    /// How many grid cells changed in it.
    pub cells: u32,
}

/// One look's answer, the params of [`method::MEDIA_MOVED`]. (v79)
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct MotionSeen {
    /// Something moved: `moved` is not empty.
    pub seen: bool,
    /// The regions that changed, biggest first, at most three.
    pub moved: Vec<Moved>,
    /// How far the whole picture slid since the last look, pixels of the delivered frame — the
    /// camera's own motion, already taken out. Large means the look was taken on the move.
    pub shift_px: [f64; 2],
    /// The fraction of the picture that changed, after the shift. Above `max_changed` nothing is
    /// reported, and this says why.
    pub changed: f64,
    /// The upright picture's size, `[width, height]`.
    pub frame: [u32; 2],
    /// The rate this look was taken at, looks per second.
    pub hz: f64,
    /// Scan time for this look, milliseconds.
    pub took_ms: f64,
    /// How dark it is: the camera's shutter time multiplied by its gain, milliseconds, read every few
    /// seconds. About 10 in a lit room, 80 in a dim one, over 300 in the dark. Absent until the first
    /// reading, and without a sensor to read. (v86)
    #[serde(skip_serializing_if = "Option::is_none")]
    pub camera_ms: Option<f64>,
}

/// What the follower sees and does, in [`RobotState::follow`]. (v71)
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct FollowState {
    /// The camera side, as a line — `looking at 8 Hz`, or why it is not.
    pub camera: String,
    /// What is being followed: `duck` or `person`. Absent with nothing in sight or remembered.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub target: Option<String>,
    /// Where it is on the floor in the robot's heading frame (+x ahead, +y left), metres — the
    /// last sighting, carried by odometry while it is remembered.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub target_m: Option<[f64; 2]>,
    /// The distance to keep from it, metres — `[follow] duck_stop_m` or `person_stop_m`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub stop_m: Option<f64>,
    /// Its foot is below the picture, so `target_m` is an upper bound and the legs do not close in.
    #[serde(default, skip_serializing_if = "not")]
    pub clipped: bool,
    /// How long since it was last seen, milliseconds.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub age_ms: Option<u64>,
    /// How many of each label the newest look found, e.g. `{"duck": 1, "person": 0}`.
    #[serde(skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub seen: std::collections::BTreeMap<String, u32>,
    /// The twist asked for this tick, `[vx, vy, vyaw]`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub twist: Option<[f64; 3]>,
    /// The head is following the target this tick.
    #[serde(default, skip_serializing_if = "not")]
    pub head: bool,
    /// The legs are the follower's this tick — false while a client stick is deflected.
    #[serde(default, skip_serializing_if = "not")]
    pub walk: bool,
}

/// The one-shot skills, plus the sit↔stand toggle. See [`method::ROBOT_DO`].
///
/// An enum rather than a free string so a typo is [`code::INVALID_PARAMS`] at the door,
/// not a silently ignored request.
/// Which one-shot skill to run, for [`Call::RobotDo`].
///
/// **A name, not an enumeration.** It was five variants — ground pick, the two kicks, the sit
/// toggle and roulade — each of which needed a `Net`, a config slot and a branch in the control
/// loop before a robot could do it. A robot's skills are now a list in its config, so what a
/// client may ask for is whatever that robot has, and `robot.subscribe`'s acknowledgement is
/// where a client learns the names rather than assuming them.
///
/// The five above are still the names a stock robot answers to. An unknown one is refused with
/// the list it does know, which is the same shape as a bad policy slot.
pub type Skill = String;

/// Which servos [`method::ROBOT_REBOOT_MOTORS`] reboots. Empty means every servo.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct RebootMotorsParams {
    pub ids: Vec<u8>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DoParams {
    pub skill: Skill,
    /// The twist this run's network is fed while it holds, in place of the constant in the
    /// skill's `[[policy.skill]]` entry. Absent — the common case — is that constant.
    ///
    /// For a policy whose command says *where* or *which* rather than "go": the object grasp reads
    /// `[x, y, 0]`, the object's place on the floor in metres from the trunk, x ahead and y left.
    /// What the three slots mean is the policy's own business.
    ///
    /// **Refused unless the skill declares a range, and outside it.** The skill's config entry
    /// says the least and the most each slot may be (`command_min`, `command_max`, written by
    /// `robotctl policy add --command-min … --command-max …`). A twist outside that on any axis
    /// is refused with the axis, the value and the range — never clamped to the nearest allowed
    /// value — and a skill with no range takes no `command` at all: a kick was trained on one
    /// constant. Numbers that are not finite are refused too.
    ///
    /// **One run, and that run or none.** The next request without it is back on the stored
    /// constant, and the unwind twist is never touched. An accepted request either starts on
    /// this twist or does not start: the loop asks the range again when the skill starts, and a
    /// chaining skill already running refuses a different twist rather than replaying its own.
    /// Only a configured skill takes one: `ground_pick` and `sit_toggle` write their own
    /// encoding into the same slots, and an emotion has no network to feed, so all three refuse
    /// it rather than ignore it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub command: Option<[f64; 3]>,
}

/// Standing body pose offsets. Continuous intent — see [`method::ROBOT_POSE`].
///
/// The trained ranges are small: z −0.025..+0.010 m, roll and pitch ±0.26 rad. The robot
/// clamps nothing here — out-of-distribution values just produce a policy leaning on inputs
/// it never saw, so the client should stay inside them.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct PoseParams {
    /// Height offset, metres. Negative crouches.
    pub z: f64,
    pub roll: f64,
    pub pitch: f64,
    /// While true the pose targets above are glided toward; `false` snaps the body back to
    /// nominal at once, which is the prototype's B-button exit.
    pub active: bool,
}

impl Default for PoseParams {
    fn default() -> Self {
        Self {
            z: 0.0,
            roll: 0.0,
            pitch: 0.0,
            active: true,
        }
    }
}

/// A goal for [`method::ROBOT_FOOTSTEP_GOAL`], in the robot's frame when asked — the **stance
/// frame**: origin midway between the two sole centres (7 mm ahead of the foot sites), x along
/// their mean heading, y left (m, m, rad). With `foot`, that foot's sole centre ends on it;
/// without, the stance centre does.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FootstepGoalParams {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub foot: Option<FootSide>,
    /// The goal is in the contact odometry's world frame — [`RobotState::odom`]'s, and
    /// [`FootstepsState`]'s — rather than the robot's frame when asked. What a client that located
    /// something in the world (a tag or an object seen by the camera) sends.
    #[serde(default, skip_serializing_if = "not")]
    pub odom: bool,
}

/// A scripted footstep pattern — see [`method::ROBOT_FOOTSTEPS`].
///
/// Landings in the stance frame at the start ([`FootstepGoalParams`]); the start soles themselves
/// are at `(0, ±spacing/2, 0)` and are not listed. microduck_rl `scripts/footsteps_patterns.py`
/// writes these with the 1:1 sheet to print.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FootstepsParams {
    pub steps: Vec<Footstep>,
}

/// One landing of a [`FootstepsParams`] pattern: which foot, and its sole-centre pose (m, m, rad).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Footstep {
    pub foot: FootSide,
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum FootSide {
    Left,
    Right,
}

/// What walking on footsteps is doing, in [`RobotState::footsteps`]. (v78)
///
/// Every pose is a planar sole-centre pose `[x, y, yaw]` (m, m, rad) in the contact odometry's
/// world — the frame of [`RobotState::odom`] — rounded to a tenth of a millimetre and of a
/// milliradian: this goes out fifty times a second and is for drawing.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FootstepsState {
    /// What is being walked: `goal` or `pattern`.
    pub mode: String,
    /// The support foot — the contact odometry's anchor foot.
    pub support: FootSide,
    /// The left and the right sole, now.
    pub soles: [[f64; 3]; 2],
    /// Where the swing foot is being sent. Fixed for the whole swing.
    pub target: [f64; 3],
    /// The landings planned after `target`, in order, as far as the planner's rollout goes
    /// ([`Self::PLAN_MAX`] at most). Empty for a pattern, and at the goal.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub plan: Vec<PlannedStep>,
    /// The planner's rollout reaches the goal. `false` is a plan that ran out of steps first.
    #[serde(default, skip_serializing_if = "not")]
    pub reaches: bool,
    /// The goal: the pose its foot is to land on. Absent for a pattern.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub goal: Option<PlannedStep>,
    /// Sole length and width, metres — what the planner was trained with, for drawing to scale.
    pub sole: [f64; 2],
    /// The last landings, oldest first ([`Self::TRAIL_MAX`] at most): where each was sent and
    /// where the odometry says it came down.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub trail: Vec<Footfall>,
    /// How it ended. Present for a moment after the last touchdown, absent while walking.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub done: Option<FootstepsDone>,
    /// An object on the floor the walk is about, `[x, y]` in the same frame, when one is known.
    /// It is [`ObjectState`]'s estimate (v79), in this frame rather than the trunk's, while
    /// `robot.object` is being asked.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub object: Option<[f64; 2]>,
}

impl FootstepsState {
    pub const PLAN_MAX: usize = 32;
    pub const TRAIL_MAX: usize = 16;
}

/// A landing that is planned, or the goal: which foot, and where.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct PlannedStep {
    pub foot: FootSide,
    pub pose: [f64; 3],
}

/// A landing that happened, in [`FootstepsState::trail`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Footfall {
    pub foot: FootSide,
    pub target: [f64; 3],
    pub landed: [f64; 3],
    /// Seconds since the touchdown before it. The policy's steps take about a quarter of a
    /// second; a "landing" well under that — the first one of a walk from rest usually is, the
    /// weight shifting off a foot that never left the floor — is a change of support and not a
    /// step, and its miss says nothing about placement.
    pub swing_s: f64,
}

/// How a walk on footsteps ended, in [`FootstepsState::done`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FootstepsDone {
    /// `reached`, `done` (a pattern walked), `cancelled` (a stop, or anything that took the
    /// robot), `gave_up` (too many touchdowns) or `timed_out` (a swing that never came down, or
    /// a walk past its time limit).
    pub outcome: String,
    /// Why, in a few words, when it was not `reached` or `done`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
    /// The stance centre's distance from where the goal put it, millimetres, and the trunk's
    /// heading error against the turn asked, degrees — after the last foot squared up, by the
    /// robot's own odometry. Absent without a goal.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub miss_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub miss_deg: Option<f64>,
    pub touchdowns: u32,
    /// The heading is still the trunk's at the last touchdown, mid-sway; the settled one
    /// replaces it a moment later and this goes false. A reader after the verdict waits for it.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub settling: bool,
}

/// Mouth opening. Continuous intent — see [`method::ROBOT_MOUTH`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct MouthParams {
    /// 0 closed, 1 fully open. Clamped by the robot.
    pub open: f64,
}

/// Which mode to switch to, for [`Call::RobotSetMode`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct SetModeParams {
    /// `"walk"` or `"roller"`. A string for the same reason [`ModeResult`] carries one: a mode
    /// this build has never heard of should come back as a refusal naming what it does know,
    /// not as a parse error with no explanation in it.
    pub mode: String,
}

/// Answer to [`Call::RobotMode`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct ModeResult {
    /// `"walk"` or `"roller"`. A string rather than an enum so a client older than a new
    /// mode reports it instead of failing to parse the answer.
    pub mode: String,
    /// Soccer mode's two switches, while soccer mode is on; absent while it is off. Here because
    /// `padd` and `netpadd` already ask `robot.mode` once a second, and soccer mode changes what
    /// the pad's buttons do. (v58)
    #[serde(skip_serializing_if = "Option::is_none")]
    pub soccer: Option<SoccerParams>,
    /// The duck on its own is switched on ([`method::ROBOT_AUTONOMOUS`]): a pad daemon then keeps
    /// quiet until its pad is touched. Absent while off. (v60)
    #[serde(default, skip_serializing_if = "not")]
    pub autonomous: bool,
    /// Laser tracking is switched on ([`method::ROBOT_LASER_TRACK`]), whether or not a dot is in
    /// sight. Absent while off. (v67)
    #[serde(default, skip_serializing_if = "not")]
    pub laser: bool,
    /// A theremin is up ([`method::ROBOT_THEREMIN`]): armed or playing. Absent while down — the
    /// loop puts it down by itself when the robot walks or goes over. (v67)
    #[serde(default, skip_serializing_if = "not")]
    pub theremin: bool,
    /// The flashlight is lit ([`method::ROBOT_FLASHLIGHT`]). Absent while off. (v67)
    #[serde(default, skip_serializing_if = "not")]
    pub flashlight: bool,
}

/// Which slot to change, and to what, for [`Call::RobotLoadPolicy`].
///
/// The two `Option`s mirror the config key this ends up writing: `[policy] walk` is an
/// `Option<PathBuf>` where unset means "resolve this slot's default for the current mode", so
/// clearing an override and asking for the default are the same operation on the wire as they
/// are on disk.
///
/// | `slot` | `path` | means |
/// |---|---|---|
/// | `Some` | `Some` | run this file in this slot |
/// | `Some` | `None` | drop this slot's override, back to the default |
/// | `None` | `None` | drop every override — "put it all back" |
/// | `None` | `Some` | refused; there is no such thing as loading one file into every slot |
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct LoadPolicyParams {
    /// `"walk"`, `"stand"`, `"sitstand"`, `"ground_pick"`, `"kick_left"`, `"kick_right"` or
    /// `"roulade"`. A string for the reason [`SetModeParams`] carries one: a slot this build
    /// does not have should be refused with the list of ones it does, not fail to parse.
    pub slot: Option<String>,
    /// The `.onnx` to run. Absolute — the daemon resolves nothing relative, because its working
    /// directory is not the caller's and a path that meant one file to each would be worse than
    /// a refusal.
    pub path: Option<String>,
}

/// Answer to [`Call::RobotPolicies`] — what is actually loaded, not what was configured.
///
/// The distinction is the point. A slot whose override failed to load reports the file it fell
/// back to in `path` and says why in `error`, so "I loaded a policy and the robot did not
/// change" has an answer that does not require reading the journal.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct PoliciesResult {
    /// `"walk"` or `"roller"` — which mode's slot defaults are in play.
    pub mode: String,
    /// Whether policies are loaded at all (`[policy] enabled`). False is a legitimate bench
    /// configuration, not a fault — the slots below then say what *would* load, and nothing is
    /// running. Without this a client cannot tell a deliberately quiet robot from a broken one.
    pub enabled: bool,
    /// One entry per slot this build has, including the empty ones.
    pub slots: Vec<PolicySlot>,
    /// The one-shot skills this robot has, in priority order — the names `robot.do` answers to.
    ///
    /// **A client cannot offer a "bow" button without knowing the robot has a bow.** Which skills
    /// exist is config now, so there is no list to compile in; the other place it is published is
    /// `robot.subscribe`'s acknowledgement, and that is a 50 Hz stream — the wrong thing to open
    /// over BLE to answer a question asked once. Here it rides the read a client already makes to
    /// show what is loaded.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub skills: Vec<String>,
    /// Whether the robot has reached its home pose, or `None` from a robot too old to say.
    ///
    /// **A skill is refused while this is false, and the refusal expires on its own.** That makes
    /// it unlike every other reason `robot.do` says no: "press Start on the pad" is true until a
    /// human acts, "no skill named …" is true until the config changes, and this one is true for
    /// about a second. A client cannot tell them apart from `accepted: false` and a sentence, and
    /// a client that just installed a policy is the one most likely to meet it — `robot.setSkill`
    /// triggers a reload, a reload sends the robot home, and the `robot.do` that follows is
    /// refused because of the call before it.
    ///
    /// Published here rather than on the 50 Hz stream for the reason `skills` is: it answers a
    /// question asked once, on the read a client already makes.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub homed: Option<bool>,

    /// Whether the duck is parked in its seat, or `None` from a robot too old to say.
    ///
    /// **"Stand up" is two different calls, and this is how a client tells which.** A duck on its
    /// feet comes up with `robot.init`. A duck in its seat is held there by the `sit_toggle` latch,
    /// which the daemon drives itself — `init` argues with that rather than winning, and what ends
    /// a sit is `robot.do sit_toggle`. A client that guessed would sit a standing duck down every
    /// other press.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sitting: Option<bool>,

    /// Why the last policy change failed, when it was not a change to one slot.
    ///
    /// **A slot's failure is reported on the slot**; this is for the two that name none — a
    /// reload and a whole-robot reset — where the answer would otherwise be a log line on the
    /// robot and silence on the wire. `robot.setSkill` accepts and then triggers a reload, so
    /// without this a client is told a skill was added and discovers it was not by pressing the
    /// button.
    ///
    /// Cleared by the next change that succeeds. The robot is running the policy it had
    /// throughout — a failed change swaps nothing — so this is *degraded*, never unhealthy.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub change_error: Option<String>,
}

/// One policy slot's state, for [`PoliciesResult`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct PolicySlot {
    /// `"walk"`, `"stand"`, …
    pub slot: String,
    /// The file running in it. Absent means the slot is empty, which is a capability this
    /// robot does not have rather than a fault — a roller with `roller_getup` off has no
    /// standing network.
    pub path: Option<String>,
    /// `"official"`, `"community"` or `"local"`. Absent when the slot is empty.
    ///
    /// A string rather than an enum so a client that predates an origin reports it verbatim
    /// instead of failing to parse a robot's answer about what it is running.
    pub origin: Option<String>,
    /// Whether config overrides this slot, as opposed to it resolving to the mode's default.
    pub overridden: bool,
    /// Why this slot is not running what was asked of it. Set when an override failed to load
    /// and the default was used instead; `path` then names what is actually running.
    pub error: Option<String>,
}

/// Which set to install, for [`Call::PolicyInstall`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct PolicyInstallParams {
    /// A revision in the policy repo — a tag like `v2`, or a branch. Absent means whatever
    /// [`Call::PolicyCheck`] calls the newest, which is the ordinary case and saves a client
    /// having to make two calls to do the obvious thing.
    pub version: Option<String>,
}

/// Which detector, for [`Call::DetectorCheck`]. (v71)
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct DetectorSelect {
    /// A name from `robotd_params::DETECTORS` — `duck`, `person`. Absent is `duck`, which is
    /// what the call meant before there was more than one.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub detector: Option<String>,
}

/// Which score to download, for [`Call::ChoraleDownload`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ChoraleDownloadParams {
    /// A Hugging Face **dataset** repo, `org/name`.
    pub repo: String,
    /// A branch, tag or commit. Absent means `main`.
    pub revision: Option<String>,
    /// Which file in the dataset. Absent means "the only `.mid` in it"; a dataset with several is
    /// a refusal naming them, not a guess.
    pub file: Option<String>,
}

/// Which downloaded piece to remove, for [`Call::ChoraleRemove`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ChoraleRemoveParams {
    /// Its beacon id, as `robotctl chorale download` printed it. 128 and up — the built-in
    /// pieces cannot be removed.
    pub piece: u8,
}

/// A downloaded chorale piece: the answer to [`Call::ChoraleDownload`] and [`Call::ChoraleRemove`].
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ChoralePiece {
    /// The beacon id it is sung under — what `robotctl chorale --piece` takes. The same on every
    /// duck that downloaded the same file.
    pub piece: u8,
    /// Its name on this robot, `<org>--<name>`.
    pub name: String,
    /// Where it is stored.
    pub path: String,
    /// The dataset and revision it came from. Empty on a removal.
    pub repo: String,
    pub revision: String,
    pub file: String,
    /// The parts it has, low to high: `bass`, `tenor`, `alto`, `soprano`.
    pub parts: Vec<String>,
    pub bpm: f64,
    pub duration_s: f64,
    /// The piece this download replaced — the same dataset downloaded before, at another
    /// revision, and so under another id. Ducks still holding the old one will not join the new.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub replaced: Option<u8>,
    /// Parts that leave the range a duck sings well in, one line each. Stored and sung anyway: a
    /// warning, so a deliberate low bass or high squeal is not refused.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub warnings: Vec<String>,
}

/// Which detector set to install, for [`Call::DetectorInstall`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct DetectorInstallParams {
    /// A revision in the detector's repo — a tag like `v2`. Absent means the newest version tag.
    pub version: Option<String>,
    /// Which detector, as [`DetectorSelect::detector`]. Absent is `duck`. (v71)
    #[serde(skip_serializing_if = "Option::is_none")]
    pub detector: Option<String>,
}

/// Answer to [`Call::PolicyCheck`].
///
/// Deliberately says what is installed *and* what exists, rather than a bare "update available".
/// A robot two versions behind, a robot ahead of its release's pin, and a robot whose Hub is
/// unreachable are three different situations, and a boolean makes them all look alike.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct PolicyCheckResult {
    /// The Hub repo the installed set came from, per its own provenance record.
    pub repo: Option<String>,
    /// The revision installed, e.g. `v1`.
    pub installed: Option<String>,
    /// The newest revision the repo offers, if the Hub could be reached.
    pub available: Option<String>,
    /// Every revision the repo offers, newest first. What makes going *back* possible.
    pub versions: Vec<String>,
    /// Why `available` is absent. An unreachable Hub is a fact to report, not an error to fail
    /// on — the robot is walking either way.
    pub unreachable: Option<String>,
}

/// Answer to [`Call::PolicyInstall`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct PolicyInstallResult {
    /// What is now live.
    pub installed: String,
    /// What was live before, when it was something else. Absent when nothing changed — and on a
    /// first install, which `first` says.
    pub previous: Option<String>,
    /// Nothing was installed before this: a detector fetched for the first time. (v71)
    #[serde(default, skip_serializing_if = "not")]
    pub first: bool,
    /// Whether `robotd` picked the new set up. False means the files are in place and the robot
    /// is still running the old ones — a restart away from correct, and worth saying so rather
    /// than reporting a success the robot has not acted on.
    pub reloaded: bool,
}

/// Which policy to fetch, for [`Call::PolicyFetch`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct PolicyFetchParams {
    /// A Hub repo, `org/name`.
    pub repo: String,
    /// A branch, tag or commit. Absent means `main`.
    pub revision: Option<String>,
    /// Which file in the repo. Absent means "the only `.onnx` in it", which is what every
    /// microduck policy repo published so far actually has — they all carry one `policy.onnx`.
    /// A repo with several is a refusal naming them, not a guess.
    pub file: Option<String>,
}

/// What a fetched policy turned out to be, for [`Call::PolicyFetch`].
///
/// Most of this comes from the repo's `manifest.json`, which the community convention already
/// carries and which is **untrusted**: it is a stranger's description of a stranger's file. It is
/// worth reading anyway, because a policy that says it is 51-D can be refused before the download
/// rather than after the robot has been asked to run it — and a manifest that lies is caught by
/// the shape gate at load, which is where the real check has always been.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PolicyFetchResult {
    /// Where it landed. This is what goes in `[policy] <slot>`.
    pub path: String,
    pub repo: String,
    pub revision: String,
    /// The commit the revision resolved to, so a moving branch can be noticed later.
    pub commit: Option<String>,
    pub file: String,
    /// `"official"` or `"community"`, by the org the repo belongs to.
    pub origin: String,
    /// The manifest's own name for it, if it had one.
    pub name: Option<String>,
    /// One line about what it does, from the manifest. Untrusted display text.
    pub description: Option<String>,
    /// The manifest's `kind` — `episodic` for a policy that returns itself to a safe pose,
    /// `perpetual` for one that holds until told otherwise. Untrusted, and what decides whether
    /// the daemon has to supply an ending.
    pub kind: Option<String>,
    /// How long the policy runs, from the manifest. Absent for a perpetual one, which has no
    /// length of its own — a caller wanting it as a one-shot has to say how long to hold it.
    pub duration_s: Option<f64>,
    /// The manifest's `action_scale`, if it declared one.
    pub action_scale: Option<f64>,
    /// Seconds a perpetual policy needs to get back to its idle command, from the manifest.
    pub unwind_s: Option<f64>,
    /// The manifest's `command.idle` — the twist that means "stop", and what a skill unwinds to.
    pub idle: Option<[f64; 3]>,
    /// The manifest's `command.encoding`: absent or `"constant"` for the skill family, `"phase"`
    /// for a ground pick, `"posture_flag"` for a sit↔stand. What decides whether the policy can
    /// be a generic one-shot at all — a phase policy fed a constant is a robot moving plausibly
    /// and wrongly.
    pub encoding: Option<String>,
    /// Whether holding the button chains another run, from the manifest.
    pub chain: bool,
    /// The manifest's `schema_version`, so a client can say which convention it read.
    pub schema_version: Option<u32>,
    /// The manifest's `entry_pose`, verbatim: `"standing"` or `"seated"` is the vocabulary, and
    /// what decides which pose the robot will start the skill in. Verbatim rather than parsed, so
    /// a client can tell "said nothing" from "said something this build does not understand" and
    /// ask the publisher for the word. Absent from an older `updaterd`.
    pub entry_pose: Option<String>,
}

/// What to search the Hub for, for [`Call::PolicySearch`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct PolicySearchParams {
    pub query: String,
}

/// What to pass [`Call::AccountLogin`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AccountLoginParams {
    /// Sign in even though this robot already belongs to an account, or is already waiting for
    /// a code to be approved.
    ///
    /// Without it, a robot that is already signed in refuses with [`code::INVALID_PARAMS`] naming
    /// the account it belongs to, and one with a live code refuses with [`code::BUSY`]. The
    /// second is the same permission as the first in a smaller size — replacing an *attempt* at
    /// belonging to somebody — and it is the only way out of a code nobody is going to approve
    /// that does not mean signing the robot out or waiting five minutes for it to expire.
    ///
    /// A superseded login is inert: it keeps its device code, and if Hugging Face approves it
    /// later the answer is dropped rather than written. That is not ceremony: `account.login` is routed to BLE and to a
    /// datachannel, so on a LAN anybody who can reach the robot can start one — and a login that
    /// silently replaced the owner would convert "was on the wifi once" into remote access that
    /// outlives being there. Taking a robot from its owner should require saying so.
    #[serde(default)]
    pub force: bool,
}

/// Answer to [`Call::AccountLogin`], and the `login` member of [`AccountStatusResult`].
///
/// RFC 8628: show `user_code` to a person, send them to `verification_uri`, and poll
/// [`Call::AccountStatus`] until it says who signed in.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct AccountLoginResult {
    /// The short code somebody types. Display it prominently — see the note on
    /// `verification_uri_complete`.
    pub user_code: String,
    /// Where they type it.
    pub verification_uri: String,
    /// RFC 8628's "page that needs no code typed into it", when a server sends one.
    ///
    /// **Hugging Face does not, and today this is `verification_uri` unchanged.** An earlier
    /// version of the robot appended `?user_code=`; HF's device page ignores the parameter and
    /// prefills nothing, so that URL read as a promise the page then broke. The field stays
    /// because it is the protocol's — a server that starts sending a real one is used with no
    /// wire change — which means a client must treat it as "somewhere to send them", not as
    /// "the code is handled".
    ///
    /// So whatever this says, a client **leads with the code and never opens a browser by
    /// itself**. The mini's app learned that the expensive way: auto-switching to Safari hid the
    /// code before the user could read it, and the page asks them to type it anyway.
    pub verification_uri_complete: String,
    /// How long the code is good for. In [`AccountStatusResult`] this is what is *left*.
    pub expires_in: u64,
    /// How often the robot polls Hugging Face, in seconds. Informational — the robot does the
    /// polling. A client polls [`Call::AccountStatus`] at whatever rate suits it.
    pub interval: u64,
}

/// Answer to [`Call::AccountStatus`].
///
/// Three independent facts rather than one state, because they genuinely are: a `force` login can
/// be in flight while the robot still belongs to the previous account, and a login that failed
/// leaves both the previous account and a reason.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct AccountStatusResult {
    /// Who this robot belongs to. `None` means it belongs to nobody and cannot be reached from
    /// outside its LAN.
    pub account: Option<Account>,
    /// A login in flight, with the code still to be approved and the time it has left.
    pub login: Option<AccountLoginResult>,
    /// Why the last login attempt failed, when one did and nothing has superseded it.
    pub last_error: Option<String>,
}

/// The account a robot belongs to, in [`AccountStatusResult`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Account {
    /// The Hugging Face username, as `/oauth/userinfo` reports it. What to show a person.
    pub username: String,
    /// Seconds until the stored access token expires, negative once it has.
    ///
    /// Present so a client can say "signed in, but this robot has not been online in a month"
    /// rather than only discovering it when the robot stops appearing. The robot refreshes on its
    /// own well before this reaches zero; it going negative means the robot could not.
    pub token_expires_in: i64,
    /// Whether a refresh token is stored, so an expiring access token can be renewed without
    /// anybody signing in again.
    pub refreshable: bool,
}

/// What to pass [`Call::VetbookShare`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct VetbookShareParams {
    /// List the duck in the Space's gallery, where anybody can find it by name and sort it by its
    /// stats. The book is public either way — the card's link needs it to be — but unlisted, only
    /// somebody given the link finds it. Each share decides again: sharing unlisted takes a listed
    /// duck back out.
    pub listed: bool,
}

/// Answer to [`Call::VetbookShare`]: where the book went, and the link to show people.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct VetbookShareResult {
    /// The page to share: the card, with buttons to post it. Its preview image is the card, so the
    /// link unfurls as the card wherever it is pasted.
    pub url: String,
    /// The card alone, as a PNG.
    pub image: String,
    /// The dataset the book was published to, `<user>/<robot name>-vetbook`.
    pub dataset: String,
    /// Which of the cards this share drew, as the Space names it: `notebook`, `purikura`,
    /// `profile`, `receipt`, `passport`, `gameboy`, `polaroid` or `fifa`.
    pub card: String,
    /// Whether the duck is in the gallery after this share. `false` from an `updaterd` predating
    /// v45, which never lists.
    pub listed: bool,
    /// The book was sent, but Hugging Face had not said it was saved when `updaterd` stopped
    /// waiting. It almost always lands a minute or so later, so this is a share, not a failure; the
    /// card's link shows "no vet book here yet" until it does. Additive: `false` from an `updaterd`
    /// that predates it, which reported the same case as a network error.
    pub pending: bool,
}

// ── os.* ─────────────────────────────────────────────────────────────────────

/// Parameters of [`Call::OsApply`]. Both optional: `{}` installs the channel's newest build.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OsApplyParams {
    /// A build from [`OsStatus::builds`], by its id — the 14-digit build time, e.g.
    /// `20261028093000`. Omit it for the channel's newest. Naming one is an explicit choice, so an
    /// older build is allowed: it is how a robot goes back to a given OS without a slot switch.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub build: Option<String>,
    /// Skip *only* the "no active remote session" preflight check, as for `update.apply`.
    #[serde(default)]
    pub interrupt_sessions: bool,
}

/// Parameters of [`Call::OsSwitch`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OsSwitchParams {
    /// Skip *only* the "no active remote session" preflight check, as for `update.apply`.
    #[serde(default)]
    pub interrupt_sessions: bool,
}

/// Parameters of [`Call::OsSet`]. Each is optional; what is absent stays as it is.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OsSetParams {
    /// Whether the robot installs the OS updates Pollen's fleet server sends it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub auto_updates: Option<bool>,
    /// The early ring of the fleet's rollouts this robot joins.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ring: Option<OsRing>,
}

/// An early ring of the fleet's OS rollouts: its robots get a release before everyone else.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum OsRing {
    /// No early ring: updates arrive with everyone's.
    None,
    /// Volunteers, second.
    BetaTester,
    /// Pollen's own robots, first.
    AlphaTester,
}

impl OsRing {
    /// The name on the wire, which is also what `microduck-osupdate rings` takes.
    pub fn as_str(self) -> &'static str {
        match self {
            OsRing::None => "none",
            OsRing::BetaTester => "beta-tester",
            OsRing::AlphaTester => "alpha-tester",
        }
    }
}

/// Parameters of [`Call::TelemetrySet`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TelemetrySetParams {
    pub enabled: bool,
}

/// Answer to both `telemetry.*` calls.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct TelemetryResult {
    /// The owner's choice, as stored.
    pub enabled: bool,
    /// Whether anything is actually sent: `enabled`, and no `MICRODUCK_TELEMETRY=0` or
    /// `DO_NOT_TRACK=1` in `updaterd`'s environment.
    pub active: bool,
}

/// Answer to every `os.*` call: the board's two slots, what its channel offers, and where an
/// update has got to.
///
/// What `microduck-osupdate status` prints, with its empty strings read as absent. Absent is
/// always "not known", never zero: a slot that was flashed rather than installed has no build, and
/// a board that has never checked has nothing `available`.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct OsStatus {
    /// What RAUC calls this board, e.g. `microduck-beta`. Bundles for anything else are refused.
    pub machine: Option<String>,
    /// The channel the board follows, e.g. `dev`. Set on the robot, in
    /// `/etc/microduck-osupdate.conf`.
    pub channel: Option<String>,
    /// The slot booted now, `A` or `B`.
    pub slot: Option<String>,
    /// The build booted now. Absent on a slot written by flashing a card rather than by an update.
    pub installed_build: Option<String>,
    /// The channel's newest build, as of the last check.
    pub available: Option<OsAvailable>,
    /// The slot not booted — what [`Call::OsSwitch`] would boot.
    pub other: Option<OsSlot>,
    /// Every build published for this machine, oldest first, each one installable by id.
    pub builds: Vec<OsBuild>,
    /// `idle`, `checking`, `downloading`, `installing` or `rebooting`.
    pub phase: String,
    /// Percent downloaded, while `phase` is `downloading`.
    pub progress: u8,
    /// The last thing the updater said: what it is doing, or why it stopped.
    pub message: Option<String>,
    /// How the last update ended, written on the boot after it: `updated to …`, `switched to …`,
    /// or `rolled back: … did not come up`.
    pub last_result: Option<String>,
    /// Whether the robot installs the fleet server's updates by itself; see [`Call::OsSet`].
    /// Absent from an image that predates the switch.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub auto_updates: Option<bool>,
    /// The early ring the robot joined, [`OsRing::None`] for none. Absent from an image that
    /// predates the switch.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ring: Option<OsRing>,
}

/// A build the channel offers.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct OsAvailable {
    pub version: String,
    pub build: String,
    /// The bundle's size in bytes, which is what is downloaded.
    pub size: u64,
}

/// The slot that is not booted.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct OsSlot {
    pub slot: Option<String>,
    /// Absent when the slot was flashed, or has never been written.
    pub build: Option<String>,
    /// Whether RAUC last saw it boot healthy. Only a good slot can be switched to.
    pub good: bool,
    /// When it was installed, as RAUC records it.
    pub installed: Option<String>,
}

/// One published build.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct OsBuild {
    pub channel: String,
    pub build: String,
    pub version: String,
}

/// Answer to [`Call::AccountLogout`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct AccountLogoutResult {
    /// Who it was signed in as, or `None` if it was not signed in at all — so a client can tell
    /// "signed out" from "there was nothing to sign out of" without asking first.
    pub was: Option<String>,
}

/// Answer to [`Call::PolicySearch`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct PolicySearchResult {
    pub models: Vec<PolicySearchHit>,
}

/// One Hub model matching a search. Everything here is written by whoever published it.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct PolicySearchHit {
    /// `org/name`.
    pub id: String,
    pub origin: String,
    pub likes: Option<u64>,
    pub downloads: Option<u64>,
    /// The one line the publisher wrote about it, from the repo's `manifest.json`.
    ///
    /// **Untrusted, and the same field the fetch path already reports.** It is a stranger's
    /// sentence about a stranger's file, so a client displays it and decides nothing on it. `None`
    /// covers a repo with no manifest, a manifest with no `description`, and one the robot could
    /// not read inside the budget a search gets — three things a reader wants the same thing from.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub description: Option<String>,
    /// A video of the policy running, as a URL, when the repo carries one.
    ///
    /// Picked by file convention rather than declared — `docs/policy-manifest.md` owns the order —
    /// because that is what publishers already do and what the policy playground already reads.
    /// A client may link it or play it; nothing on the robot fetches it.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub preview: Option<String>,
}

impl PolicySearchHit {
    /// The lines that go under a hit's own line: what the publisher said, and the clip.
    ///
    /// Here rather than in each client because `robotctl` and `duckctl` both print this list, and
    /// two renderings of the same answer would drift exactly where somebody is comparing one tool
    /// against the other. What each tool keeps is its own: the id column it pads, and the next
    /// command it suggests, which is not the same command on the robot as it is over a radio.
    ///
    /// **The quotes are load-bearing.** The description is a stranger's sentence about a
    /// stranger's file, and quoting it is what says the tool is repeating rather than asserting —
    /// the same shape `policy fetch` prints it in.
    pub fn details(&self) -> Vec<String> {
        let mut lines = Vec::new();
        if let Some(description) = &self.description {
            lines.push(format!("  \"{description}\""));
        }
        if let Some(preview) = &self.preview {
            lines.push(format!("  {preview}"));
        }
        lines
    }
}

/// How often a subscriber wants [`method::ROBOT_STATE`].
///
/// Decimation is per-subscriber and happens server-side, so a dashboard asking for 10 Hz
/// costs the robot a tenth of what a digital twin asking for 50 Hz does — and neither can
/// slow the control loop, which publishes into a bounded buffer and never waits.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct SubscribeParams {
    /// Absent means every tick.
    pub hz: Option<u32>,
}

/// Answer to [`Call::RobotSubscribe`].
///
/// Carries what is **constant for the life of the process** — which policy this `robotd` is
/// running — so a client can name it without the per-tick frame repeating it fifty times a
/// second. [`RobotState::policy`] says which policy *drove this tick* (`walk`, `stand`,
/// `held`); this says which network that is, which is the question anyone comparing two
/// gaits is actually asking.
///
/// `accepted` keeps the shape [`IntentResult`] had here, so a client reading only that field
/// is unaffected.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct SubscribeResult {
    pub accepted: bool,
    /// Walking policy, as a file name rather than a path: the directory is the release
    /// directory, which `robotctl version` already reports, and the file name is the part
    /// that differs between two builds someone is comparing.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub walk: Option<String>,
    /// Standing policy, when one is configured. Without it the walking policy runs at every
    /// velocity — a real configuration, and one worth being able to see.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub stand: Option<String>,
    /// Why nothing is driving, when nothing is: the policy is disabled in params, or it was
    /// wanted and could not be loaded. Those are different situations — the first is a
    /// legitimate bench configuration, the second is a robot that should be rolled back —
    /// and both are invisible in a stream whose `policy` field just says `held`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub unavailable: Option<String>,
    /// The skill networks this process loaded, as file names, same reasoning as `walk`.
    /// Absent means that skill is not available on this robot.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sitstand: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ground_pick: Option<String>,
    /// The configurable one-shot skills this robot has, in priority order, and the names
    /// `robot.do` answers to. A list rather than a field per skill, because which skills a robot
    /// has is now config: a client learns them here instead of assuming five. The emotions in
    /// `[emotions] dir` come last.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub skills: Vec<String>,
}

/// Whether the policy should run. Discrete intent — see [`method::ROBOT_ENABLE`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EnableParams {
    pub on: bool,
    /// Flip the robot's current state instead of setting `on` (which is then ignored).
    ///
    /// This is the gamepad's Start button, and it exists because the alternative was the
    /// client keeping its own on/off belief — which drifts from the robot's the moment
    /// anything else moves the state (`robot.relax`, the shutdown sequence, either side
    /// restarting), and a stale belief turns Start into a button that does nothing every
    /// other press. The robot owns the toggle, so a press always means "the other one".
    ///
    /// Toggling OFF returns the robot to its home pose — commanded directly, the
    /// prototype's "returning to default pose" — so the next toggle ON hands the policy a
    /// robot already standing at home. The reply's `reason` names the state the robot
    /// ended in.
    #[serde(default)]
    pub toggle: bool,
}

/// What an apply should move to.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Target {
    /// Whatever the source advertises as newest.
    Latest,
    /// An exact version — the primitive that makes release testing scriptable.
    Exact(semver::Version),
    /// A named ref — a branch, in practice. The source maps it to a tag it can fetch.
    ///
    /// Exists so nobody has to type `0.2.0-dev.17.abc1234` to install a teammate's branch.
    /// The version inside is still unique per build; this is a *pointer* to whichever build
    /// that branch published last, which is why the tag it resolves to moves.
    ///
    /// Like [`Target::Exact`], this deliberately bypasses the downgrade guard: a dev build
    /// is a semver prerelease and therefore sorts *below* the release it precedes, so every
    /// install of one looks like a downgrade. Refusing them would make the flow useless,
    /// and an operator naming a ref is stating intent as explicitly as naming a version.
    Ref(String),
    /// The newest **release candidate** — what `release.yml` published to `staging` and
    /// nobody has promoted yet.
    ///
    /// A candidate is unreachable any other way. It is flagged as a prerelease on GitHub, so
    /// [`Target::Latest`] skips it by design — that filter is what keeps a robot from drifting
    /// onto a build no one has validated, and it has no opt-out. This variant is the opt-*in*:
    /// an operator with root saying "the one being tested", once.
    ///
    /// The candidate carries the same version the promoted release will (`0.3.0`, not
    /// `0.3.0-rc1`) and is signed with the same release key. What separates the two streams is
    /// the tag it lives under, which is why resolving this needs its own prefix rather than a
    /// flag on the existing one.
    Staging,
    /// A named candidate, when the newest is not the one wanted — reinstalling the candidate a
    /// board already ran after a rollback, or comparing two of them.
    StagingExact(semver::Version),
}

#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ApplyOptions {
    /// Run every check (fetch, verify, compatibility, space) and stop before the symlink
    /// swap.
    #[serde(default)]
    pub dry_run: bool,
    /// Skip *only* the "no active remote session" preflight check. Never bypasses
    /// signature, hash or compatibility — those have no override.
    #[serde(default)]
    pub interrupt_sessions: bool,
    /// Take the release from this directory **on the robot** instead of the component's
    /// configured source. The laptop-to-board path: `scripts/dev-push.sh`.
    ///
    /// Changes where the bytes come from, not what is trusted. The directory is read by
    /// the same `LocalDir` source the tests and the offline installer use, so the
    /// manifest signature, the artifact hash and the compatibility checks all still have
    /// to pass — a locally built release installs because the dev key is in the robot's
    /// trusted set, not because anything is skipped.
    ///
    /// A `String` rather than a `PathBuf` because this is a JSON wire type: a path that
    /// is not UTF-8 cannot cross this socket in either form, and the plain type says so
    /// instead of failing at serialisation. It is also interpreted by `updaterd`, whose
    /// working directory is `/` — so a client sends an absolute path, and `robotctl`
    /// resolves one before it gets here.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub from_dir: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ApplyParams {
    pub component: ComponentId,
    pub target: Target,
    #[serde(default)]
    pub options: ApplyOptions,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SelectParams {
    pub component: ComponentId,
    pub version: semver::Version,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PinParams {
    pub component: ComponentId,
    /// `None` unpins.
    pub version: Option<semver::Version>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LogParams {
    pub limit: usize,
}

/// Which run to transcribe.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ShowParams {
    /// `None` means the most recent run, which is what someone debugging an update that has
    /// just happened wants and should not have to look up first.
    pub run: Option<u64>,
}

/// Join a wifi network.
///
/// [`Debug`] is hand-written to redact `psk`, and that is the point of the type. Every other
/// params struct derives it, and a derived one here would put a customer's wifi password into
/// the journal the first time any service logged a request it could not handle — `configd`,
/// `btd` and `robotctl` all log calls, and the credential-carrying one must not be readable
/// afterwards by anyone who can run `journalctl`.
#[derive(Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NetConnectParams {
    pub ssid: String,
    /// `None` for an open network. Either a passphrase or a 64-hex pre-shared key;
    /// NetworkManager accepts both and we pass it through unexamined.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub psk: Option<String>,
}

impl std::fmt::Debug for NetConnectParams {
    /// Whether a key was supplied is diagnostically useful — "wrong password" and "no password
    /// sent for a secured network" are different bugs — so the *presence* is shown and the
    /// value never is.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("NetConnectParams")
            .field("ssid", &self.ssid)
            .field(
                "psk",
                if self.psk.is_some() {
                    &"<redacted>"
                } else {
                    &"<none>"
                },
            )
            .finish()
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NetForgetParams {
    pub ssid: String,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SetNameParams {
    pub name: String,
}

/// What to pass [`Call::SystemSetLooks`]: see [`Looks`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SetLooksParams {
    pub colour: String,
    pub pattern: String,
}

/// Prove knowledge of the pairing PIN.
///
/// [`Debug`] is hand-written to redact the PIN, for the same reason [`NetConnectParams`] is: this
/// is the only thing standing between a paired-but-unauthenticated peer and the robot, and a
/// journal is the wrong place for it.
#[derive(Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AuthenticateParams {
    pub pin: String,
}

impl std::fmt::Debug for AuthenticateParams {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("AuthenticateParams")
            .field("pin", &"<redacted>")
            .finish()
    }
}

/// Answer to [`Call::SystemAuthenticate`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct AuthenticateResult {
    pub authenticated: bool,
    /// Tries left before the transport closes the session. Zero means this was the last one.
    ///
    /// Reported so a client can say "two attempts left" rather than silently losing its
    /// connection — and so a brute-force attempt is visibly rationed.
    pub attempts_remaining: u32,
}

/// Set the Bluetooth pairing PIN.
///
/// A **string, not an integer**, because leading zeros are significant: the default is `000000`,
/// and a `u32` would store that as 0 and display it as "0". The robot and the phone must agree
/// on six characters.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SetPairingPinParams {
    pub pin: String,
}

// ── pad.* parameters ─────────────────────────────────────────────────────────

/// Pair the gamepad that is in pairing mode now.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PadPairParams {
    /// Which pad, when the address is already known. **Omit it in the normal case**: the point of
    /// this call is not having to find a MAC address first, so the robot looks for a pad that
    /// is in pairing mode and takes it. Supplying one narrows the search to that address, which
    /// is what a room with several pads in it needs.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mac: Option<String>,

    /// How long to look, in seconds. `None` means the service's own default.
    ///
    /// A parameter because the caller knows something the robot does not: whoever typed this is
    /// standing there holding the pad's pairing button, and a phone app offering "keep looking"
    /// needs a longer window than a script does.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub timeout_seconds: Option<u32>,
}

/// Forget one pad, by address.
///
/// The address, not "the connected one": forgetting is what you do to a pad that is *not* in the
/// room any more — a colleague's controller that still steals the bond on boot — so identifying it
/// by its current connection state would name the wrong thing.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PadForgetParams {
    pub mac: String,
}

// ── results ──────────────────────────────────────────────────────────────────

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct HelloResult {
    pub api_version: u32,
    pub daemon_version: Option<semver::Version>,
    /// Source revision of the **running** binary, or `None` for a build that did not come
    /// from CI (someone's laptop). Always serialised, including as `null`, so the wire
    /// shape does not depend on the value.
    pub revision: Option<String>,
}

/// Metadata preceding the binary tail of a local `media.frame` response.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct MediaFrameHeader {
    pub width: u32,
    pub height: u32,
    pub format: String,
    pub bytes: usize,
    pub captured_at_unix_us: u128,
    /// Degrees clockwise the camera is mounted from upright — the same number `media.video`
    /// tells a WebRTC peer, and zero when `--flip-in-pipeline` already turned these pixels.
    ///
    /// **Carried rather than written down.** The geometry above describes the bytes exactly as
    /// they are, and a consumer cannot recover the mount from them: a 180° mount is
    /// indistinguishable from an upright one, and a quarter turn is only a guess from the aspect
    /// ratio. A recorder building a dataset needs the angle programmatically, and a human
    /// converting a frame should not have to find a document to learn their picture is sideways.
    pub rotate: u32,
}
impl MediaFrameHeader {
    /// Bound allocation and reject malformed geometry before decoding pixels.
    pub fn valid_uyvy(&self) -> bool {
        self.width > 0
            && self.height > 0
            && self.width.is_multiple_of(2)
            && self.format == "UYVY"
            && matches!(self.rotate, 0 | 90 | 180 | 270)
            && self.bytes <= 16 * 1024 * 1024
            && (self.width as usize)
                .checked_mul(self.height as usize)
                .and_then(|n| n.checked_mul(2))
                == Some(self.bytes)
    }
}

/// Where an in-flight update has got to. Mirrors the state machine in
/// `docs/design/updater-design.md` §7.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Phase {
    Idle,
    Preflight,
    Checking,
    Downloading,
    Verifying,
    Extracting,
    RunningPreHook,
    Swapping,
    RunningPostHook,
    Applying,
    HealthGate,
    Committing,
    RollingBack,
}

/// Payload of a [`method::PROGRESS`] notification.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Progress {
    pub component: ComponentId,
    pub phase: Phase,
    /// 0-100 where meaningful (downloads); `None` otherwise.
    pub percent: Option<u8>,
    pub detail: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ComponentStatus {
    pub component: ComponentId,
    pub installed: Option<semver::Version>,
    pub phase: Phase,
    /// `None` when no health probe is configured.
    ///
    /// `Some(true)` only for a robot that reported healthy. Four different verdicts answer
    /// `Some(false)` — including *degraded*, which the health gate deliberately **commits** a
    /// release onto — so this boolean cannot be shown to anyone on its own. Read it with
    /// [`Self::degraded`] and [`Self::reason`].
    pub healthy: Option<bool>,
    /// Set when the fault belongs to the board rather than to the installed release.
    ///
    /// The same meaning as [`HealthResult::degraded`], and true in exactly the cases the health
    /// gate would commit — so a bench board with its servo supply off is `healthy: Some(false)`
    /// with this set, and nothing is wrong with the release it is running.
    ///
    /// Sent because it was needed and missing: `robotctl update status` printed `UNHEALTHY` for
    /// such a board, which is what made a release that had rolled back for an unrelated reason
    /// look as though the missing policy set had caused it.
    ///
    /// Only meaningful when `healthy` is `Some(false)`. Defaults to false, so an older
    /// `updaterd` that does not send it still reads as the strict verdict it meant.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub degraded: bool,
    /// The verdict in words: the reason `robotd` gave, or what went wrong in the asking.
    /// Absent for a healthy robot and for a component with no probe.
    ///
    /// Also where the two verdicts the booleans cannot tell apart go — a `robotd` that did not
    /// answer at all, and one that answered in a shape this `updaterd` cannot parse, which is a
    /// robot that is very likely fine. Both fail the gate; only this string says which happened.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
    pub pinned: Option<semver::Version>,
    pub last_attempt: Option<LogEntry>,
    /// When this component's update source last answered with a manifest that verified, unix
    /// seconds. `None` on a board where it never has, and from an `updaterd` older than v35.
    ///
    /// A robot that cannot reach its source reads exactly like one with nothing to install: the
    /// scheduled check fails and every other field here stays the same. How long ago the source
    /// last answered is what shows it. A source replaying an old signed manifest still answers,
    /// so this does not catch that one; `updater-design.md` §8.4.2 has what would.
    pub last_checked: Option<i64>,
    /// The last check of this component's source, answered or not. `None` before the first one
    /// on this board, and from an `updaterd` older than [`API_CHECK_ATTEMPT`].
    ///
    /// What turns an absent [`Self::last_checked`] into one of two things: no attempt yet, which
    /// is a board that has just started, or attempts that failed, which is the robot that cannot
    /// reach its source — and the error says why.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub last_check_attempt: Option<CheckAttempt>,
}

/// One check of an update source: when, and what went wrong if it did not get an answer.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct CheckAttempt {
    /// Unix seconds, by the board's clock at the time — which is recorded even when it had not
    /// synced, unlike [`ComponentStatus::last_checked`], because a clock TLS rejects is one of the
    /// reasons a check fails.
    pub at: i64,
    /// Why the check got no answer: the fetch, the signature or the channel. `None` when it got
    /// one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
}

/// The API version [`ComponentStatus::last_checked`] arrived in.
///
/// A client needs it to read the absent field, because absent means two opposite things: an
/// `updaterd` older than this cannot say, and a newer one saying nothing means the source has
/// never answered on this board — which is the state a robot blocked since first boot is in, and
/// the one worth warning about. Without the version they are the same silence, and the case the
/// report exists for is the one that reads as "fine".
pub const API_LAST_CHECKED: u32 = 35;

/// The API version [`ComponentStatus::last_check_attempt`] arrived in. Read the same way as
/// [`API_LAST_CHECKED`]: from this version on, absent means no check has run yet.
pub const API_CHECK_ATTEMPT: u32 = 37;

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct InstalledRelease {
    pub version: semver::Version,
    pub active: bool,
    pub golden: bool,
    /// Git SHA of the build, for provenance.
    pub source_revision: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "state", rename_all = "snake_case")]
pub enum CheckResult {
    UpToDate {
        installed: semver::Version,
    },
    Available {
        installed: Option<semver::Version>,
        candidate: semver::Version,
        /// True when `min_supported` makes this update non-optional.
        mandatory: bool,
        changelog: Option<String>,
    },
    /// A newer version exists but cannot be installed here.
    Incompatible {
        candidate: semver::Version,
        reason: String,
    },
}

/// Result of an apply / rollback / select.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "outcome", rename_all = "snake_case")]
pub enum ApplyResult {
    Applied {
        from: Option<semver::Version>,
        to: semver::Version,
    },
    AlreadyCurrent {
        version: semver::Version,
        /// Units running something other than `version`, which this outcome has scheduled a restart
        /// for. Empty in the ordinary case, where nothing was installed because nothing needed to be.
        ///
        /// It earns a field rather than only a log line because "already current" is otherwise
        /// indistinguishable from "already current, and a daemon is not running it" — the state that
        /// made a recovery command look like a confirmation that there was nothing to recover.
        ///
        /// `default`, so an older `updaterd`'s reply still parses: it reports no stale units because
        /// it did not look, which reads the same as finding none. `ApplyResult` does not
        /// `deny_unknown_fields`, so an older client ignores the field rather than failing to decode
        /// the outcome of an update it just performed.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        stale: Vec<String>,
    },
    /// Everything verified; stopped before the swap because `dry_run` was set.
    DryRunPassed { candidate: semver::Version },
    /// Applied, failed its gate, reverted. The robot is on `reverted_to`.
    RolledBack {
        attempted: semver::Version,
        reverted_to: Option<semver::Version>,
        reason: String,
    },
    /// Failed its gate with **nowhere to revert to** — a first install that never came up,
    /// no previous release and no golden configured. Distinct from `RolledBack` because
    /// nothing was reverted: the robot needs operator or factory intervention.
    Stuck {
        version: semver::Version,
        reason: String,
    },
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct LogEntry {
    /// Unix seconds. Stamped when the attempt *finished*, not when it started — the entry is
    /// written on the way out of `apply`. Anyone reading backwards from here for the run's own
    /// logs has to walk backwards; [`RunTranscript`] carries both ends and spares them that.
    pub at: i64,
    pub component: ComponentId,
    pub from: Option<semver::Version>,
    pub to: Option<semver::Version>,
    pub outcome: Outcome,
    /// Which transcript holds what this attempt actually did — [`Call::Show`]'s argument.
    ///
    /// `None` for entries written before transcripts existed, and for an attempt that failed
    /// before one could be opened. `default` and `skip_serializing_if`, so an old log file still
    /// parses and a new one still means something to an older client.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub run: Option<u64>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Outcome {
    Success,
    RolledBack {
        reason: String,
    },
    /// Refused before anything changed.
    Aborted {
        reason: String,
    },
    /// Changed, failed its check, and left live: nothing reverted it. The release the entry's `to`
    /// names is what runs now.
    Stuck {
        reason: String,
    },
}

/// One line of an update's transcript.
///
/// **On disk, not only in the journal**, for the reason the update log itself is
/// (`updater::journal`): the record of what an update did must survive the symlink swap, the
/// rollback, and the power loss the update may itself have provoked. `/var/log` on this board is
/// zram, so the journal survives a clean reboot and not a power cut — and a power cut is one of
/// the likelier endings of exactly the updates someone needs this for.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct RunRecord {
    /// Unix seconds.
    pub at: i64,
    /// Flattened, so a line of the file reads as one flat object. This file is meant to be
    /// `cat`ed and `grep`ed on a board where `robotctl` may itself be the thing that is broken,
    /// and `{"at":…,"event":{"event":"phase",…}}` is worse to read than `{"at":…,"event":"phase",…}`.
    #[serde(flatten)]
    pub event: RunEvent,
}

/// What happened, at one moment of one update.
///
/// Typed rather than a free-text line, because the renderer aligns and colours these and a
/// machine reading `--json` should not have to parse prose. [`Self::Note`] is the escape hatch
/// for the genuinely shapeless, and a variant this release does not know decodes as
/// [`Self::Unrecognised`] rather than failing the whole transcript — a newer `updaterd`'s
/// record must stay readable by the `robotctl` that is on the board asking about it, which
/// during a partial update is precisely the pairing that exists.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "event", rename_all = "snake_case")]
pub enum RunEvent {
    /// The run opened: what was asked for, by whom, and what was live at the time.
    Began {
        component: ComponentId,
        /// The target as the caller named it — `latest`, `0.1.4`, `ref my-branch`, `staging`,
        /// `dir /home/pi/push`. Rendered, not structured: it exists to be read back to whoever
        /// is asking "what did I actually run", and `Target` already carries the structure.
        target: String,
        /// The release live when the run began.
        installed: Option<semver::Version>,
        /// Where the manifest was going to be fetched from.
        source: String,
        /// `uid=1000 gid=1000 pid=2317`, from `SO_PEERCRED`. `None` for the unattended path and
        /// for the sideload CLI, where there is no peer.
        requested_by: Option<String>,
    },
    /// A phase boundary. The backbone of the transcript.
    Phase {
        phase: Phase,
        detail: Option<String>,
    },
    /// The manifest that passed its signature check — every fact that decides what follows.
    Manifest {
        version: semver::Version,
        sha256: String,
        bytes: Option<u64>,
        url: Option<String>,
        /// Which trusted key verified it. A set of keys is allowed, so which one matters.
        signed_by: Option<String>,
        source_revision: Option<String>,
    },
    /// A hook ran, with its output verbatim. The richest thing in the file: this is the ONNX
    /// Runtime and GStreamer install talking, and its whole report is the answer to "can this
    /// board encode H.264 at this release".
    Hook {
        hook: String,
        exit_code: Option<i32>,
        output: String,
    },
    /// A unit was restarted, reloaded, or scheduled for restart, and how that went.
    Unit {
        unit: String,
        action: String,
        detail: Option<String>,
    },
    /// The health gate's verdict — the thing that decides commit versus rollback.
    Health {
        passed: bool,
        detail: Option<String>,
    },
    /// Worth writing down, with no shape of its own.
    Note { text: String },
    /// How the run ended. Absent from a transcript whose run was cut short — by the deferred
    /// restart of `updaterd` itself, or by the power going away — and that absence is the point:
    /// a transcript with no `ended` is a run whose verdict is elsewhere.
    Ended {
        /// The update log's verdict, where this run produced one. `None` for the two outcomes the
        /// log deliberately does not keep — a dry run, and an apply that found nothing to do —
        /// which are still perfectly good runs to have a transcript of.
        outcome: Option<Outcome>,
        /// One sentence, always. What `robotctl update show` prints as the last line, and what
        /// spares a reader from having to interpret the tagged outcome above it.
        summary: String,
    },
    /// The per-run caps stopped the writer, and this many events were dropped after it.
    ///
    /// A typed event rather than a flag on the transcript, because it has a *place*: everything
    /// before it was recorded, everything between it and the end was not. A boolean could say
    /// that something was missing but not where the hole is.
    Truncated { dropped: u64 },
    /// A variant from a later release. Kept as a placeholder so one unknown line does not cost
    /// the reader the rest of the run.
    #[serde(other)]
    Unrecognised,
}

/// Answer to [`Call::Show`]: one run, in full.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct RunTranscript {
    pub run: u64,
    pub component: ComponentId,
    /// Oldest first. This is a story and it is read forwards.
    pub events: Vec<RunRecord>,
    /// Every run still on disk, newest first — so a client that asked for the latest can say
    /// what else there is without a second call.
    #[serde(default)]
    pub available: Vec<u64>,
}

/// Answer to [`Call::RobotSafeToRestart`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SafeToRestartResult {
    pub safe: bool,
    /// Why not, when `safe` is false. Displayable.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
}

/// Answer to [`Call::RobotHealth`].
///
/// A robot that is up but *not* healthy must say so rather than fail to answer: the
/// difference decides whether an update rolls back for a known reason or for a timeout.
// No `Eq`: the battery reading is a float. Nothing compares these for exact equality
// outside tests, where `PartialEq` is what `assert_eq!` needs anyway.
//
// `Default` is "nothing known": not healthy, nothing measured. That is the honest starting
// point — and it means the next reported field added here does not break every caller that
// builds one.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct HealthResult {
    pub healthy: bool,
    /// Set when the reason is a property of the *board*, not of the running release.
    ///
    /// The whole point of the health gate is to answer "did this release break the robot?".
    /// A robot with no servo power answers nothing about the release: it reported exactly
    /// the same before the swap, and reverting cannot change it — so rolling back only
    /// wastes an update and churns the boot counter. Such conditions are reported here so
    /// the gate can commit anyway, while a release that genuinely broke the control loop
    /// still reverts.
    ///
    /// Only meaningful when `healthy` is false. Defaults to false, so an older `robotd`
    /// that does not send it keeps the previous strict behaviour.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub degraded: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
    /// Motor-bus voltage, when it has been read.
    ///
    /// **Reported, never judged.** Nothing here may influence `healthy` or `degraded`: a flat
    /// pack is a fact about the robot, and a release rolled back over one would be replaced by
    /// a release judged on the same flat pack — so the robot could not be updated at all until
    /// someone charged it. It rides on this method because this is the one a human already
    /// asks (`robotctl health`), not because the gate has any use for it.
    ///
    /// Absent means *not known yet* — the first second after startup, a bus that cannot
    /// answer, or an older `robotd`. Absent is not zero volts, and a client must not render
    /// it as an empty battery.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub battery: Option<Battery>,
    /// The Goal PWM `robotd` last wrote to every servo, out of 885 (100 % duty), when
    /// `bus.battery_voltage_based_pwm_limit` is on: it follows the battery so the motors see
    /// ~6 V. Absent when the switch is off, before the first write, and from an older `robotd`.
    /// Reported, never judged — same rule as the battery.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub goal_pwm: Option<u16>,
    /// Hottest servo, when temperatures have been read. Same rule as the battery: reported,
    /// never judged.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub motors: Option<MotorThermal>,
    /// Board temperature in °C — the hottest of the SoC's thermal zones.
    ///
    /// Distinct from [`Self::motors`], and the pair is the point: a robot that has been walking
    /// has hot *servos*, while a board in a warm enclosure with a blocked vent has a hot *SoC*
    /// and cool motors. They fail differently and are fixed differently, and one number cannot
    /// stand for both.
    ///
    /// Absent off Linux, and on a kernel without thermal sysfs.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cpu_temp_c: Option<f64>,
    /// What the board is allowed to clock at, and how far the thermal governor has wound it
    /// down. Reported, never judged — same rule as the battery above.
    ///
    /// Travels beside [`Self::cpu_temp_c`] because the temperature alone does not say what the
    /// heat is costing: a board sitting at 95 °C has already been cut to a fraction of its
    /// clock, and a duck walking badly at that point is short of CPU, not short of policy.
    ///
    /// Absent off Linux, and on a kernel with no `cpufreq` sysfs.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cpu_throttle: Option<CpuThrottle>,
    /// The control loop's own numbers — the ones `healthy` was decided from.
    ///
    /// Carried so a verdict can be *checked* rather than taken on faith. "unhealthy: control
    /// loop at 43.9 Hz" is a better bug report when the reader can also see that the loop has
    /// ticked two million times and missed none of its deadlines, which says late wakeups
    /// rather than overrunning work.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub control_loop: Option<LoopHealth>,
    /// What the motor bus is doing. Present on every answer; the zero values are meaningful
    /// ("no failures"), not missing data.
    #[serde(default)]
    pub bus: BusHealth,
    /// Orientation source. Absent from an older `robotd`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub imu: Option<ImuHealth>,
}

/// The control loop's rate and timing.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LoopHealth {
    /// What the loop is configured to run at, so the achieved figure means something without
    /// the reader having the params file open.
    pub target_hz: f64,
    /// Achieved rate over the last window. `None` until the first window closes — which is
    /// *unknown*, not zero: a rate of 0 Hz describes a stopped loop, and printing that for
    /// the first second of every robot's uptime would be a lie.
    pub achieved_hz: Option<f64>,
    pub ticks: u64,
    /// Ticks whose work overran the period, cumulative. Distinct from a rate shortfall: this
    /// is the loop doing too much, a low rate is the loop being woken late, and telling them
    /// apart is the difference between optimising and fixing a timer.
    pub missed: u64,
    /// Age of the last completed tick. Large means wedged.
    pub last_tick_age_ms: u64,
}

/// The motor bus, as the loop sees it.
///
/// `#[serde(default)]` for the reason spelled out on [`ImuHealth`], and it applies here even more
/// plainly: these are failure counters whose zero the doc comments below already call meaningful.
/// An older `robotd` that omits one is saying "no failures", not "unknown".
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct BusHealth {
    /// Consecutive failed reads; any success resets it. One is ordinary on a serial bus,
    /// which is why the cumulative count is not what is reported.
    pub consecutive_errors: u32,
    /// Failed attempts to bring the bus up at all. Non-zero means the loop has never
    /// commanded anything and is still waiting for a robot to answer — the signature of
    /// servo power being off.
    pub startup_failures: u32,
    /// The expected servo IDs ([`JOINT_IDS`]) that did not answer the last ping round, in that
    /// table's order. Rounds run while `robotd` waits for the bus, and on a running loop during a
    /// run of failed reads (non-zero `consecutive_errors`). Empty on a working bus, before the
    /// first round, and when the port would not open or the ping itself failed. All fifteen is
    /// servo power off; some of them is servos unplugged, and naming them is the point.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub missing: Vec<u8>,
}

impl BusHealth {
    /// Whether some servos answer and these do not — a robot that is there, with parts of it
    /// missing, as opposed to no robot at all.
    pub fn partly_missing(&self) -> bool {
        !self.missing.is_empty() && self.missing.len() < JOINT_IDS.len()
    }

    /// The missing servos as people read them: `32 head_yaw, 33 head_roll`.
    pub fn describe_missing(&self) -> String {
        self.missing
            .iter()
            .map(|&id| match joint_of(id) {
                Some(joint) => format!("{id} {joint}"),
                None => id.to_string(),
            })
            .collect::<Vec<_>>()
            .join(", ")
    }
}

/// The IMU board, which rides the motor bus.
///
/// `#[serde(default)]` on the struct, not on each field, and for the same reason the parent
/// [`HealthResult`] carries `Default`: **a field added here must not make a newer reader reject
/// an older `robotd` outright.** It did once. `consecutive_stale_blocks` was added below and
/// released, and a branch predating it sent an `imu` section without the field — so a resident
/// `updaterd` failed to parse the whole reply, `health` collapsed it to `Unreachable`, and the
/// gate reverted a release from a robot that was serving its socket and running its loop at
/// 50 Hz. An hour to find, because nothing in "not healthy within 30s: unreachable" points at a
/// missing JSON field.
///
/// Sound here because every zero is *honest*: not converged, no stale reads, no run. Each one
/// reads as "nothing to report", which is exactly what an older sender is saying. That argument
/// is what makes this safe, and it is why the sibling sections carrying measurements —
/// [`Battery`], [`MotorThermal`], [`LoopHealth`] — do **not** get the same treatment: a
/// defaulted `percent: 0.0` would render as a flat pack on a robot with a full one.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct ImuHealth {
    /// Has the orientation filter converged?
    pub ready: bool,
    /// Reads that returned the previous sample unchanged, cumulative since startup.
    ///
    /// Sporadic hits are ordinary and say nothing about whether orientation is live *now*: the
    /// control loop and the board keep their own clocks, so a tick landing inside one board
    /// refresh legitimately sees the same bytes twice. Useful for scale — a handful over an
    /// hour is a healthy board — and misleading on its own, which is why it travels with the
    /// run below rather than being reported alone.
    pub stale_blocks: u64,
    /// Length of the current unbroken run of stale reads; any fresh block resets it to zero.
    ///
    /// This is the one worth alarming on. A board that has stopped fusing keeps answering the
    /// `sync_read` — so the bus reports no error and `ready` stays true — and repeats itself on
    /// every tick, which makes the run climb without bound. See [`ImuHealth::frozen`].
    pub consecutive_stale_blocks: u64,
    /// Every servo answered its ping and the IMU board did not — the same rounds as
    /// [`BusHealth::missing`]. While the bus is coming up `robotd` waits rather than run without
    /// orientation, so this is also why it is not ticking; on a running loop it is why the reads
    /// are failing. Cleared once a read succeeds.
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub missing: bool,
}

impl ImuHealth {
    /// Run length at which orientation is called frozen rather than hiccuping.
    ///
    /// 25 reads is half a second at 50 Hz: long enough that no ordinary hiccup reaches it, short
    /// enough to be prompt, and the same span `SflpDecoder::ready` waits for before it will
    /// treat the chip's output as a measurement. `duck-control`'s journal warning uses the same
    /// number — deliberately, so the log and the report agree about what "frozen" means — but
    /// keeps its own copy, because the hardware layer does not depend on this IPC vocabulary.
    pub const FROZEN_RUN: u64 = 25;

    /// Is orientation frozen *now*, as opposed to having hiccuped at some point?
    ///
    /// The distinction is the whole reason both counters exist: reporting any non-zero total as
    /// a possible dead IMU meant a healthy robot wore an alarm for its entire uptime, and a
    /// warning that fires on a healthy robot is a warning nobody reads.
    pub fn frozen(&self) -> bool {
        self.consecutive_stale_blocks >= Self::FROZEN_RUN
    }
}

/// How hard the board is being clocked down, and what it is being clocked down to.
///
/// Two readings of one thing, because either alone is half an answer. The level is the thermal
/// governor's own action — it says *heat* is the cause — but it is an index into a frequency
/// table, so "6 of 6" tells nobody what the robot lost. The ceiling is what it lost, in the
/// units the board is specified in, but a low ceiling can also be a userspace policy rather
/// than heat. Together they say both, and disagreeing (`level: 0` under a lowered ceiling) is
/// itself the useful reading.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct CpuThrottle {
    /// The cpufreq cooling device's current state: 0 is unthrottled, `max_level` is as far down
    /// as the governor can go.
    pub level: u32,
    /// The deepest state that device has, so `level` means something without the reader
    /// knowing the board. Zero when no cpufreq cooling device was found — the ceiling below is
    /// then the whole answer.
    pub max_level: u32,
    /// What the CPU may currently clock to, in kHz — the kernel's `scaling_max_freq`, not the
    /// instantaneous frequency. The instantaneous one is mostly a statement about how busy the
    /// board is; this is a statement about what it is *allowed* to do.
    pub khz: u32,
    /// What it could clock to cold, in kHz — `cpuinfo_max_freq`.
    pub max_khz: u32,
}

impl CpuThrottle {
    /// Is anything holding the clock down?
    ///
    /// Either reading counts. The governor having wound the level up is the ordinary case, and
    /// a ceiling below the hardware maximum with the level still at zero is the other one —
    /// somebody pinned it from userspace, which is worth seeing rather than hiding because the
    /// thermal governor was not the one who did it.
    pub fn throttled(&self) -> bool {
        self.level > 0 || (self.max_khz > 0 && self.khz < self.max_khz)
    }
}

/// Servo case temperature, reduced to the part worth acting on.
///
/// The hottest joint rather than a mean over fifteen: a knee holding a squat runs far hotter
/// than the mouth, and averaging hides the one servo approaching the overheat shutdown its
/// error mask latches on.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MotorThermal {
    /// Name of the hottest joint, as [`JOINT_NAMES`] spells it.
    pub hottest: String,
    pub max_c: f64,
    pub mean_c: f64,
}

/// Motor-bus voltage, and what fraction of a pack that is.
///
/// Both, deliberately. Volts is the measurement; percent is a *mapping* over a pack the
/// robot knows and a client should not have to (`duck_control::model::battery_percent`).
/// The prototype shipped volts only, and the mapping was duplicated into the app — which is
/// how two screens end up disagreeing about the same battery.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Battery {
    pub volts: f64,
    pub percent: f64,
}

impl Battery {
    /// The percentages a reading is coloured at, by every client that shows one.
    ///
    /// Not display taste: 0% is `duck_control::model::BATTERY_EMPTY_V`, which is the voltage at
    /// which `robotd` sits the robot down and cuts power. The percentage is a countdown to that,
    /// so the last fifth of it is worth seeing from across a room. Here rather than in a client,
    /// so `robotctl monitor` and `duckctl udp-pad` cannot disagree about the same pack.
    pub const LOW_PCT: f64 = 30.0;
    pub const CRITICAL_PCT: f64 = 15.0;
}

impl HealthResult {
    /// [`Self::goal_pwm`] at 100 % duty: the XL330's factory PWM Limit, which
    /// `duck_control::model::GOAL_PWM_MAX` also names — that crate does not depend on this one.
    pub const GOAL_PWM_FULL: u16 = 885;
}

/// Answer to a discrete intent — [`Call::RobotStop`], [`Call::RobotEnable`].
///
/// `accepted: false` is a normal outcome, not an error: safety may refuse to enable a
/// policy on a fallen robot, and the caller needs to know *why* rather than receiving a
/// JSON-RPC error that reads as "something broke".
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct IntentResult {
    pub accepted: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
}

impl IntentResult {
    pub fn accepted() -> Self {
        Self {
            accepted: true,
            reason: None,
        }
    }

    /// Accepted, and there was nothing to do — the robot is already in the state asked for.
    ///
    /// Distinct from [`Self::accepted`] only by carrying a reason, which is the whole signal: an
    /// acceptance that queued no work still succeeded, but a caller that then waits for something
    /// to change is waiting for a change that is never coming. `robot.loadPolicy` is the case
    /// this exists for — resetting a slot that was never overridden would otherwise send the
    /// robot home, reload every network and come back to exactly what it was running.
    pub fn already(reason: impl Into<String>) -> Self {
        Self {
            accepted: true,
            reason: Some(reason.into()),
        }
    }

    pub fn refused(reason: impl Into<String>) -> Self {
        Self {
            accepted: false,
            reason: Some(reason.into()),
        }
    }
}

/// What the robot is doing, pushed as [`method::ROBOT_STATE`].
///
/// **It reports what was refused, not just what happened.** Safety clamps things
/// constantly, and a client watching the robot ignore its command with no explanation
/// cannot tell a bug from a limit. That is why `applied` and `limited_by` exist beside
/// `requested` rather than the stream carrying only outcomes.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RobotState {
    /// Seconds since the daemon started. Monotonic: it is for correlating samples, not for
    /// telling the time.
    pub t: f64,
    #[serde(rename = "move")]
    pub movement: MoveState,
    pub head: [f64; 4],
    /// Which policy drove this tick: `walk`, `stand`, or `held` when none did.
    pub policy: String,
    pub safety: SafetyState,
    #[serde(rename = "loop")]
    pub control_loop: LoopState,
    /// Measured joint angles, radians, indexed as [`JOINT_NAMES`].
    pub joints: Vec<f64>,
    /// What was commanded, so a viewer can show tracking error rather than guessing at it.
    pub targets: Vec<f64>,
    /// Measured joint velocities, rad/s, indexed as [`JOINT_NAMES`].
    ///
    /// Read in the same twelve-byte block as [`Self::joints`] — `present_pwm`,
    /// `present_current`, `present_velocity`, `present_position` are contiguous at register 124,
    /// so the control loop already has this every tick at no extra bus cost. It stopped at the
    /// wire only because nothing had asked for it.
    ///
    /// Differencing [`Self::joints`] between frames is not the same thing: a subscriber
    /// decimated to 10 Hz differences across five ticks, and any dropped frame silently
    /// becomes a velocity spike.
    ///
    /// `default` so a frame from a `robotd` predating this field still parses, on the same rule
    /// as [`Self::odom`]. Empty means *not reported*, which is not the same as a robot at rest —
    /// a client must not render it as zero velocity.
    ///
    /// Three things make it empty, and nothing on the wire tells them apart: a daemon older
    /// than v36; a backend with nothing to measure — `--fake` has no servos, and a simulator
    /// may send no load for [`Self::currents_ma`]; and `[control] publish_velocity_and_load =
    /// false` in `robotd.toml`, which is how an operator takes the bytes off the stream. All
    /// three say the same thing — this robot is not telling you — and none of them is a zero.
    /// (v36)
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub velocities: Vec<f64>,
    /// Present current magnitude per joint, mA, indexed as [`JOINT_NAMES`].
    ///
    /// Magnitude, not a signed current: the sign is dropped in the bus driver
    /// (`duck_control::bus`, the `.abs()` on the present-current word), not in the control
    /// loop and not here. What a consumer wants is load, and load is what this is.
    ///
    /// **Direction is not recoverable from [`Self::velocities`].** That works while a joint is
    /// moving, and the cases this field exists for are the still ones: a joint holding a squat,
    /// a foot taking weight and a hand pressing on the beak are all near-zero velocity at
    /// non-zero current, where a push and a pull read alike. Wanting the direction of an
    /// external force is a reason to carry the sign, not something to derive downstream.
    ///
    /// This is the robot's only measure of external force. Those three, and a servo on its way
    /// to latching its overload shutdown, are visible here and nowhere else on this wire.
    ///
    /// Same `default` rule as [`Self::velocities`], and the same three ways of being empty:
    /// empty is *not reported*, never zero load. (v36)
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub currents_ma: Vec<f64>,
    /// Each joint's impact guard, indexed as [`JOINT_NAMES`]: 0 armed, 1 braking after an
    /// impact, 2 holding softly until the goal comes back past the position. `null` for a servo
    /// whose firmware has no guard — anything but ROBOTIS's V3 and V4.
    ///
    /// Read after the tick's goal positions are written, and only on ticks with a subscriber, so
    /// a robot nobody is recording runs the bus it always did. Empty when no servo has the guard,
    /// or the read failed. (v53)
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub impact_guard: Vec<Option<u8>>,
    /// Where contact odometry believes the robot is. `default` so a frame from
    /// a `robotd` predating the estimator still parses — zeros, like a robot
    /// that has not moved.
    #[serde(default)]
    pub odom: OdomState,
    /// What the ToF theremin is doing, when one is being played. Absent while the
    /// instrument is down — see [`ThereminState`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub theremin: Option<ThereminState>,
    /// What laser tracking sees and does, while it is switched on. Absent otherwise — see
    /// [`LaserTrackState`]. (v52)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub laser: Option<LaserTrackState>,
    /// What soccer mode is doing, while it is on. Absent otherwise — see [`SoccerState`]. (v58)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub soccer: Option<SoccerState>,
    /// What the follower sees and does, while `[follow]` is on. Absent otherwise — see
    /// [`FollowState`]. (v71)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub follow: Option<FollowState>,
    /// What walking on footsteps is doing, while a goal or pattern runs and for a moment after.
    /// Absent otherwise — see [`FootstepsState`]. (v78)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub footsteps: Option<FootstepsState>,
    /// Where the object on the floor is, while somebody is asking ([`method::ROBOT_OBJECT`]).
    /// Absent otherwise — see [`ObjectState`]. (v79)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub object: Option<ObjectState>,
    /// What the fetch is doing ([`method::ROBOT_FETCH`]), while it runs and for a few seconds
    /// after it ends. Absent otherwise — see [`FetchState`]. (v80)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fetch: Option<FetchState>,
    /// The head camera's pose and model, while [`RobotState::footsteps`] or
    /// [`RobotState::fetch`] is there: what a client needs to draw their floor points into the
    /// video. Absent otherwise — see [`CameraView`]. (v82)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub camera_view: Option<CameraView>,
    /// The duck on its own is switched on ([`method::ROBOT_AUTONOMOUS`]) — what `autod` obeys.
    /// Absent while off. (v60)
    #[serde(default, skip_serializing_if = "not")]
    pub autonomous: bool,
    /// Who has the robot to themselves ([`method::ROBOT_RESERVE`]). Absent while nobody does. (v88)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reserved: Option<String>,
    /// What the chorale is doing, when one is running. Absent otherwise, which is the ordinary
    /// state of a duck — see [`ChoraleState`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chorale: Option<ChoraleState>,
    /// Other ducks heard over Bluetooth lately, singing or only present, nearest first. Empty
    /// while this duck is neither in a chorale nor present (`[social] presence`). (v91)
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub ducks: Vec<DuckAround>,
    /// `CLOCK_MONOTONIC` at this tick, nanoseconds — the same clock as [`TofFrame::t_ns`], so a
    /// mapper can put a state sample and a depth frame on one axis. Zero from a daemon predating
    /// it; `t` is still the loop's own elapsed time. (v24)
    #[serde(default)]
    pub t_ns: u64,
    /// The trunk IMU as the loop read it this tick. Absent from a daemon predating it, or while
    /// no sensors have been read. (v24)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub imu: Option<ImuState>,
    /// Where the camera and the ToF sensor are in the trunk frame at this tick's measured head
    /// joints, from the same head FK `robot.look` uses. Published so a client that pairs a picture
    /// with a pose never carries its own copy of the kinematics. (v24)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub frames: Option<FramesState>,
    /// Every body's pose in the trunk frame this tick, in [`ModelResult::skeleton`] order, from the
    /// same head FK `robot.look` uses — the whole skeleton, so a viewer can draw the robot moving
    /// for real. `frames` is a few leaves of this. Empty from a daemon predating it. (v25)
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub skeleton: Vec<PoseState>,
    /// What the microphone makes of the room. Absent while nothing is listening:
    /// `[audio] pet_detect` off, no microphone, or a daemon predating v60.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hearing: Option<HearingState>,
}

/// What the microphone hears, in [`RobotState::hearing`]. (v60)
///
/// Petting is a level: someone is scratching the head now. Noises and voices are events, so they
/// are **counters** rather than flags. A subscriber decimated to 5 Hz, or one that missed a frame,
/// still sees that something happened, by the counter having moved. Both start at zero when
/// `robotd` starts.
///
/// They count everything the microphone heard, including the duck's own voice. Telling the duck
/// apart from the room is the consumer's job, because only the consumer knows what it asked the
/// duck to say.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct HearingState {
    pub petting: bool,
    /// Sharp transients: a clap, a bang, a dropped object.
    pub noises: u32,
    /// Sustained utterances: someone talking to the duck, or quacking at it.
    pub voices: u32,
}

/// The trunk IMU, in [`RobotState::imu`]. Trunk frame: x forward, y left, z up.
#[derive(Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ImuState {
    /// Angular velocity, rad/s.
    pub gyro: [f64; 3],
    /// Orientation trunk → world, scalar-first `[w, x, y, z]`. The world is the IMU's own
    /// gravity-aligned frame with an arbitrary yaw at boot — the same frame `odom` lives in.
    pub quat: [f64; 4],
}

/// A pose in the trunk frame: position in metres, orientation scalar-first `[w, x, y, z]`.
#[derive(Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PoseState {
    pub pos: [f64; 3],
    pub quat: [f64; 4],
}

/// Sensor poses in the trunk frame, in [`RobotState::frames`].
///
/// Conventions, stated once: `camera` is the OpenCV camera frame (+x right, +y down, +z along
/// the optical axis) — the frame intrinsics and a pixel's ray are expressed in. `tof` is the
/// VL53L5CX/L8CX integration frame (+x along the optical axis, +y left, +z up), the frame
/// [`ModelResult::tof_beams`] is stated in. Both come from `kinematics::head::HeadFk`.
#[derive(Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct FramesState {
    pub camera: PoseState,
    pub tof: PoseState,
    /// The head IMU in the trunk frame: the face board's LSM6DSV16X, from the same head FK.
    /// Rotating a `head_imu.stream` vector by it puts the sample in the trunk frame. Its axes are
    /// the head's — x forward, y left, z up with the head level — the axes `robotd` gives the
    /// samples in, and parallel to the camera's site. Absent from a daemon predating it. (v24)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub head_imu: Option<PoseState>,
}

/// Answer to [`Call::RobotModel`]: the geometry that does not change while the robot runs.
///
/// Everything a mapper needs beyond the per-tick poses in [`RobotState::frames`], so that the
/// kinematics stay in one place — the `kinematics` crate — and a laptop or a server asks rather
/// than transcribes. Angles and distances in radians and metres.
#[derive(Debug, Default, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ModelResult {
    /// Which MJCF asset the numbers come from, e.g. `alpha`.
    pub asset: String,
    /// Height of the trunk origin above the floor when standing at rest.
    pub trunk_height_m: f64,
    /// Every joint, in [`RobotState::joints`] order.
    pub joint_names: Vec<String>,
    /// The four head joints in the order [`RobotState::head`] uses.
    pub head_joints: Vec<String>,
    /// Unit direction of each ToF zone in the sensor frame, row-major like
    /// [`TofFrame::distance_mm`]: row 0 is the top of the grid, column 0 the sensor's left.
    pub tof_beams: Vec<[f64; 3]>,
    /// The sensor's field of view per axis, degrees.
    pub tof_fov_deg: f64,
    /// Sensor poses at every head joint zero — a fixed reference; the live ones are in
    /// [`RobotState::frames`].
    pub frames_at_zero: FramesState,
    /// The body tree the per-tick [`RobotState::skeleton`] poses are stated in: each link's name
    /// and parent, in the same order. Empty from a daemon predating it. (v25)
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub skeleton: Vec<SkeletonLink>,
}

/// One link in the body tree — a name and its parent — so a viewer can match a
/// [`RobotState::skeleton`] pose to a link and draw the edge to its parent. (v25)
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SkeletonLink {
    /// The MJCF body name, e.g. `trunk_base`, `upper_leg_left`.
    pub name: String,
    /// Index of this link's parent in [`ModelResult::skeleton`], or `None` for the root.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub parent: Option<usize>,
}

/// Another duck heard over Bluetooth, in [`RobotState::ducks`]. (v91)
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct DuckAround {
    /// Its beacon id ([`ChoraleBeacon::id`]): the same duck tomorrow, derived from its serial.
    pub id: u16,
    /// The signal's strength when last heard, dBm. A rough nearness, and noisy: walls, bodies and
    /// the antennas' angle move it as much as distance does.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rssi: Option<i16>,
    /// How long ago it was last heard, milliseconds.
    pub age_ms: u64,
    /// It is singing in a chorale, rather than only present.
    #[serde(default, skip_serializing_if = "not")]
    pub singing: bool,
    /// It would sing: singing, or in a chorale waiting for company — not only present. (v92)
    #[serde(default, skip_serializing_if = "not")]
    pub willing: bool,
}

/// What the duck chorale is doing, in [`RobotState`].
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ChoraleState {
    /// Looking for other ducks — on the air and scanning.
    pub listening: bool,
    /// Which part this duck is singing: `bass`, `tenor`, `alto`, `soprano`. `None` while it is
    /// listening, alone, or waiting to be seated by a conductor.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub part: Option<String>,
    /// A conductor has been adopted and the phase lock is still filling — the state between
    /// "waiting for company" and "singing". Carried because a readout that showed both as
    /// "listening" hid a locking failure through three debugging sessions.
    #[serde(default, skip_serializing_if = "not")]
    pub joining: bool,
    /// How far into the piece, in beats. `None` when not singing.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub beats: Option<f64>,
    /// How many ducks are singing, this one included.
    pub voices: u32,
}

/// The head camera as a projection of the odometry's world, at [`RobotState::t_ns`]: enough to
/// put a point of the floor — a footstep, the object — into the picture the camera sends.
///
/// **The client projects, not the robot.** The points are already in the state
/// ([`FootstepsState`], [`FetchState`]) and do not move; only the camera does. Sending its pose
/// is two dozen numbers a message whatever the plan's length, and lets the client pick — and
/// interpolate — the pose of the frame it is *showing*, which is a hundred milliseconds or more
/// behind this one. Projected here, every outline would be a few hundred numbers, at the state
/// stream's rate, for a frame the client has not received yet.
///
/// A world point `p` is seen at `c = rot · (p − eye)`, in the camera's own axes (x right, y
/// down, z ahead); in front of it when `c.z > 0`, at the ray `[c.x / c.z, c.y / c.z]`, which
/// the lens model turns into a pixel of the `width`×`height` upright frame: with `r² = x² + y²`
/// and `distortion` = `k1 k2 p1 p2 k3` (OpenCV's order; empty for none),
/// `x' = x·(1 + k1 r² + k2 r⁴ + k3 r⁶) + 2 p1 x y + p2 (r² + 2x²)`,
/// `y' = y·(1 + k1 r² + k2 r⁴ + k3 r⁶) + p1 (r² + 2y²) + 2 p2 x y`, `u = fx·x' + cx`,
/// `v = fy·y' + cy`. A ray whose radius is `max_radius` or more has no pixel: the polynomial
/// folds back there.
#[derive(Debug, Default, Clone, PartialEq, Serialize, Deserialize)]
pub struct CameraView {
    pub width: u32,
    pub height: u32,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub distortion: Vec<f64>,
    /// The ray radius from which the lens model no longer gives a pixel. Absent: no limit.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_radius: Option<f64>,
    /// The camera's centre in the odometry's world, metres.
    pub eye: [f64; 3],
    /// World to camera, row by row. The measured mount correction (`[object] camera_yaw_deg`,
    /// `camera_pitch_deg`) is in it.
    pub rot: [f64; 9],
    /// The floor's height in that world: the z of every footstep.
    pub floor_z: f64,
}

/// The contact-odometry estimate: trunk pose in the world frame the IMU chose
/// at boot. There is no magnetometer and no absolute reference — this frame is
/// "wherever the robot was when it came up", which is exactly what relative
/// motion (walked distance, turn angle, a ToF map) needs and all it promises.
#[derive(Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct OdomState {
    /// Trunk position, metres. Z is height above the ground plane.
    pub position: [f64; 3],
    /// Heading, radians.
    pub yaw: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MoveState {
    pub requested: [f64; 3],
    pub applied: [f64; 3],
    /// The [`HelloParams::client`] name of the connection whose `robot.move` filled the twist
    /// slot. Absent if that client never named itself, if nothing has driven yet, or if the
    /// daemon predates v60. With `limited_by` free of `deadman`, it says who is driving now.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
    /// Empty when the command went through untouched.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub limited_by: Vec<String>,
}

// `Eq` is gone with the arrival of a float: gravity is a measurement, and exact equality on
// one is not a comparison anybody should be offered.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SafetyState {
    pub fallen: bool,
    /// Gains have been dropped so the robot yields.
    pub limp: bool,
    /// Projected gravity in the trunk frame, the input `fallen` is decided from. Upright is
    /// about `[0, 0, -1]`.
    ///
    /// Reported because the verdict alone is not diagnosable: "the robot is down" and "the
    /// IMU is mounted differently than this build assumes" produce an identical `fallen`, and
    /// telling them apart otherwise means stopping the daemon and reaching for another tool.
    #[serde(default)]
    pub gravity: [f64; 3],
    /// Position P gain last written to the servos, or `None` before the first write.
    ///
    /// What the robot is actually running at, not what was asked for: safety overrides the
    /// requested gain when it decides the robot has fallen, and that override was invisible.
    #[serde(default)]
    pub gain: Option<u16>,
    /// Somebody is holding the robot: the pick-up detector (`[pickup]`) has paused the policy
    /// and the legs hold the pause pose until it is put back down. A state of the robot, like
    /// `fallen`, rather than a policy — while it is true `policy` reads `held`.
    ///
    /// Absent from a `robotd` that predates the detector, which reads as never picked up.
    #[serde(default)]
    pub picked_up: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LoopState {
    /// Achieved rate over the last window. Zero until the first window closes.
    pub hz: f64,
    /// Ticks whose work overran the period, cumulative.
    pub missed: u64,
}

/// Answer to [`Call::RobotModelApi`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ModelApiResult {
    /// Sensor-input / actuator-output contract this build implements
    /// (`updater-design.md` §5.5).
    pub model_api: u32,
}

// ── net.* results ────────────────────────────────────────────────────────────

/// What the wifi link is doing.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum NetState {
    /// Associated and addressed.
    Connected,
    /// Trying. A client should poll rather than conclude anything.
    Connecting,
    /// A wifi device exists and is idle.
    Disconnected,
    /// No wifi device, or nothing managing it. Distinct from `Disconnected` because it is a
    /// provisioning problem rather than a network one — on this robot it means the board is
    /// still on netplan (`scripts/migrate-network.sh`).
    Unavailable,
}

/// Answer to [`Call::NetStatus`]. Every field beyond `state` is absent when not connected.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct NetStatusResult {
    pub state: NetState,
    pub ssid: Option<String>,
    /// 0-100. NetworkManager's own scale, not dBm — a percentage is what a phone shows.
    pub signal: Option<u8>,
    pub ip4: Option<String>,
    pub ip6: Option<String>,
    /// The wifi interface's hardware address. Useful as a stable robot identifier until
    /// provisioning gives us a real serial (`updater-design.md` §5.7).
    pub mac: Option<String>,
    pub iface: Option<String>,
    /// The `net.connect` in flight, if there is one. (v57)
    ///
    /// Present from the moment `configd` accepts the call until it answers, and only then: an
    /// autoconnect NetworkManager starts on its own shows as `connecting` with no `joining`. While
    /// it is present, the other fields still describe the link as it is — which, early in a join,
    /// can be the network the robot is about to leave.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub joining: Option<Joining>,
}

/// How far a `net.connect` has got. See [`NetStatusResult::joining`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Joining {
    /// The network asked for.
    pub ssid: String,
    pub step: JoinStep,
    /// Since `configd` accepted the call.
    pub elapsed_seconds: u32,
    /// The longest `configd` will take before answering `timeout`, counted from the same instant.
    /// An upper bound for a progress bar, not an estimate: most joins finish well inside it.
    pub timeout_seconds: u32,
}

/// One stage of a join, in the order a successful one passes through them.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum JoinStep {
    /// Looking for the network before touching any profile — a few seconds.
    Scanning,
    /// NetworkManager is preparing the radio and associating with the access point.
    Associating,
    /// The WPA handshake: this is where a passphrase is checked.
    Authenticating,
    /// The access point rejected the handshake and NetworkManager is asking for a key, which
    /// nothing on the robot will supply. Almost always a wrong passphrase; the call answers
    /// `bad_key` shortly after.
    KeyRejected,
    /// Associated; waiting for an address, which on a busy network is where the time goes.
    Addressing,
}

/// How a network is secured. What a client needs in order to know whether to ask for a
/// password, and which kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Security {
    Open,
    /// WEP. Reported so a client can say "too old to join" rather than failing obscurely.
    Wep,
    WpaPsk,
    Wpa3Sae,
    /// 802.1X. Needs a username and certificate flow this API does not have, so it is
    /// reported and refused rather than half-attempted.
    Enterprise,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Network {
    pub ssid: String,
    /// 0-100.
    pub signal: u8,
    pub security: Security,
    /// True when a stored profile already exists, so a client can offer "connect" rather than
    /// asking for a password it does not need.
    pub saved: bool,
}

/// Answer to [`Call::NetScan`], strongest first.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct NetScanResult {
    pub networks: Vec<Network>,
}

/// Why a join failed.
///
/// The distinction exists because it is the whole reason NetworkManager was chosen over
/// netplan: "you typed the password wrong" is the single most common provisioning failure, and
/// a client that cannot say so leaves the user with nothing to do.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ConnectFailure {
    /// Authentication rejected. Ask for the password again.
    BadKey,
    /// The SSID was not there. Ask them to move closer or check the name.
    NotFound,
    /// Associated but never finished — usually DHCP. Retrying may work.
    Timeout,
    /// Refused before trying: enterprise security, or a PSK missing for a secured network.
    Unsupported,
    Other,
}

/// Answer to [`Call::NetConnect`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "outcome", rename_all = "snake_case")]
pub enum ConnectResult {
    Connected {
        ssid: String,
        /// Present once DHCP has finished, which is what makes the robot actually reachable.
        ip4: Option<String>,
    },
    Failed {
        reason: ConnectFailure,
        /// NetworkManager's own words, for a support ticket. Never shown as the primary
        /// message: `reason` is what a client should act on.
        detail: Option<String>,
    },
}

/// Answer to [`Call::NetForget`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ForgetResult {
    /// False when there was no such stored network — not an error, and a client should not
    /// present it as one.
    pub removed: bool,
}

// ── system.* results ─────────────────────────────────────────────────────────

/// Answer to [`Call::SystemInfo`].
///
/// Version deliberately absent: `hello` carries the running build and `update.status` the
/// installed release, and those are different questions (`architecture.md` §8.3). Repeating
/// one of them here would be the third place to get it wrong.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SystemInfoResult {
    /// The robot's name, as advertised over BLE and shown in an app.
    pub name: String,
    /// Per-device identity: the SoC serial, which the default name is derived from.
    ///
    /// The durable handle a client should key on. It outlives a rename, and it outlives a change of
    /// Bluetooth address — which is not hypothetical, so an app that remembers a robot by its
    /// peripheral identifier alone will lose it (`app-path-design.md` §8.6).
    ///
    /// `None` where there is none to read rather than a fabricated value; the robot then falls back
    /// to its hostname for a name.
    pub serial: Option<String>,
    pub uptime_seconds: u64,
    /// This robot is a duck in MuJoCo, not a duck on a desk.
    ///
    /// **One fact, declared once, so nothing downstream has to infer it.** `mediad` puts it in the
    /// `meta` it registers with, so a simulated duck is marked as such in its owner's robot list
    /// rather than sitting there looking like hardware somebody could walk over to; `robotctl`
    /// says it too. The alternative was every client deciding for itself from a serial that starts
    /// with `sim-`, which is a convention three places would have to agree on and one of them
    /// would get wrong.
    ///
    /// `serde(default)` for the reason every field here has it: an older daemon does not send it,
    /// and absent means a real robot — which is right for every robot built so far.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub simulated: bool,
    /// What its owner says it looks like. Absent: nobody has said, or an older daemon.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub looks: Option<Looks>,
}

/// The shell colour and sticker pattern the owner picked in the app; the robot cannot see its own
/// shell. Answer to [`Call::SystemSetLooks`], and part of [`SystemInfoResult`].
///
/// **Words, not enums.** The app owns the catalogue (`graphite`, `wave`; `none` for a plain shell),
/// so a new sticker there needs no robot release, and whoever draws one it does not know falls back
/// to the default head.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Looks {
    pub colour: String,
    pub pattern: String,
}

/// Answer to [`Call::SystemSetName`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SetNameResult {
    /// The name as stored, which may be a trimmed version of what was asked for. A client
    /// should display this rather than what it sent.
    pub name: String,
}

/// Answer to [`Call::SystemPairingPin`] and [`Call::SystemSetPairingPin`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PairingPinResult {
    /// Six digits, leading zeros included.
    pub pin: String,
    /// True while the robot is still on the factory PIN.
    ///
    /// Worth a field rather than leaving callers to compare against a constant: a default PIN
    /// authorises nothing, because everyone in radio range knows it, and every client should be
    /// able to say so without hardcoding the value.
    pub is_default: bool,
}

/// Answer to [`Call::SystemReboot`].
///
/// The reboot is *scheduled*, not immediate, and the delay is what makes this answerable at
/// all: a daemon that rebooted inside the call would drop the connection before responding,
/// and every client would have to treat a broken pipe as success.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct RebootResult {
    pub in_seconds: u64,
}

// ── pad.* results ────────────────────────────────────────────────────────────

/// A gamepad this robot knows about.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Pad {
    /// `78:86:2E:BB:13:28`. The identity everything else here is keyed on.
    pub mac: String,
    /// As the pad calls itself — "Xbox Wireless Controller". Empty when BlueZ has no name for it
    /// yet, which happens between discovery and pairing.
    pub name: String,
    /// Bonded: keys exchanged, so it can reconnect without pairing again.
    pub paired: bool,
    /// Trusted: BlueZ accepts its connection **without anyone approving it**, which is what makes
    /// the pad work after a reboot with nobody logged in. A paired-but-untrusted pad looks paired
    /// and does not reconnect, which is why this is reported separately rather than folded in.
    pub trusted: bool,
    /// Connected right now. This is the one that answers "why is the robot not moving".
    pub connected: bool,
    /// How full its battery is, when the robot knows: a connected pad `padd` could ask, read
    /// recently. Absent otherwise — which is most pads, and says nothing about the battery. (v65)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub battery: Option<PadBattery>,
}

/// A pad's battery, as the pad reports it: a level, not a percentage.
///
/// A Switch pad says one of five levels in every subcommand reply, and a clone answers nothing
/// finer — the voltage query that a genuine one answers comes back empty. So the steps are the
/// pad's own and nothing here pretends to more precision than it gave.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct PadBattery {
    pub level: PadBatteryLevel,
    /// On a cable and charging.
    pub charging: bool,
}

/// See [`PadBattery`]. The names are the levels the pad reports, from the top.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PadBatteryLevel {
    Full,
    Medium,
    Low,
    Critical,
    Empty,
}

impl PadBatteryLevel {
    /// From the high nibble of a Switch report's battery byte with its charging bit (the lowest)
    /// cleared: 8, 6, 4, 2, 0. An odd step a pad never sends is read as the one below it.
    pub fn from_switch(step: u8) -> Self {
        match step & 0x0e {
            8.. => Self::Full,
            6 => Self::Medium,
            4 => Self::Low,
            2 => Self::Critical,
            _ => Self::Empty,
        }
    }

    /// Worth telling someone about before the pad dies mid-drive.
    pub fn is_low(self) -> bool {
        matches!(self, Self::Low | Self::Critical | Self::Empty)
    }

    /// As a person would say it: "full", "low".
    pub fn word(self) -> &'static str {
        match self {
            Self::Full => "full",
            Self::Medium => "medium",
            Self::Low => "low",
            Self::Critical => "critical",
            Self::Empty => "empty",
        }
    }
}

impl PadBattery {
    /// From a Switch report's battery byte (byte 2 of a `0x21` or `0x30` input report): the high
    /// nibble is the level, its lowest bit charging; the low nibble is connection info, ignored.
    pub fn from_switch_byte(byte: u8) -> Self {
        let high = byte >> 4;
        Self {
            level: PadBatteryLevel::from_switch(high),
            charging: high & 1 == 1,
        }
    }
}

/// How a pad's battery gets from `padd`, which can ask the pad, to `configd`, which answers
/// `pad.status` — and to `robotctl monitor`, on the robot.
///
/// **A file, because `configd` cannot ask the pad itself.** It runs with `PrivateDevices=yes`: its
/// `/dev` is made once when it starts, and a pad's hidraw node appears when the pad connects. `padd`
/// is already following the pad from connect to disconnect, so it asks, and writes what it heard
/// here; a reader takes it only while it is fresh ([`read_fresh`]).
pub mod pad_battery {
    use super::PadBattery;
    use serde::{Deserialize, Serialize};

    /// Under `padd`'s `RuntimeDirectory=`, so it is gone with the daemon and with the boot.
    pub const FILE: &str = "/run/padd/pad-battery.json";

    /// How old a reading may be and still be shown. `padd` asks every minute; five missed answers
    /// is a `padd` that stopped, or a pad that stopped answering, and a level from then is a guess.
    pub const STALE_S: u64 = 300;

    /// What [`FILE`] holds.
    #[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
    pub struct Reading {
        /// The pad's address, as BlueZ writes it: `98:B6:E9:5E:BB:DB`. What a reader matches the
        /// reading to its pad by.
        pub mac: String,
        #[serde(flatten)]
        pub battery: PadBattery,
        /// When the pad said it, in seconds since the epoch.
        pub read_s: u64,
    }

    /// The reading in `path`, if there is one, it parses, and it is no older than [`STALE_S`] at
    /// `now_s`. A reading from the future — a clock that stepped back — is taken: refusing it would
    /// hide the battery until the clock caught up, for no better answer.
    pub fn read_fresh(path: &std::path::Path, now_s: u64) -> Option<Reading> {
        let text = std::fs::read_to_string(path).ok()?;
        let reading: Reading = serde_json::from_str(&text).ok()?;
        (now_s.saturating_sub(reading.read_s) <= STALE_S).then_some(reading)
    }

    /// `pads` with the reading put on the connected pad it is about, if any.
    pub fn attach(pads: &mut [super::Pad], reading: Option<&Reading>) {
        let Some(reading) = reading else { return };
        if let Some(pad) = pads
            .iter_mut()
            .find(|p| p.connected && p.mac.eq_ignore_ascii_case(&reading.mac))
        {
            pad.battery = Some(reading.battery);
        }
    }
}

/// Whether one of the robot's units is running, as systemd sees it.
///
/// Named for the unit rather than for `padd`, which is where it started: the same answers are what
/// [`ServiceUnit`] needs about every daemon. The wire form is unchanged by that rename — these
/// serialise as their own names, not as the type's.
///
/// **`Restarting` and `Failed` are here because folding them into their neighbours made a robot
/// with an unplugged camera report a healthy one.** `mediad` exits when it cannot build a pipeline
/// and `Restart=always` brings it back five seconds later, forever; systemd calls that
/// `ActiveState=activating`, `SubState=auto-restart`. Read as `Active` — which is what happened,
/// for `padd`'s good reason about a daemon still connecting at boot — it printed as a running
/// daemon, and because systemd deletes `RuntimeDirectory=` on every stop there was no
/// [`Identity`] to name a build either. The whole of a crash loop reached the operator as
/// `active · build unknown (old)`: the one explanation that could not be true, since every daemon
/// in this workspace has published its identity since the commit that introduced it.
///
/// `Failed` splits out for the smaller version of the same complaint: it read as `Inactive`, which
/// is also what a deliberate `systemctl stop` reads as, and those are not the same news.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum UnitState {
    /// Running. With a connected pad, the robot is drivable.
    Active,
    /// Between processes: it exited and systemd is starting it again. Once for an ordinary restart,
    /// or every `RestartSec=` for a daemon that cannot start at all — this state cannot tell those
    /// apart, and nothing that reads it should pretend otherwise.
    Restarting,
    /// It could not start, and systemd has stopped trying.
    Failed,
    /// The unit exists and is not running, because something stopped it. A robot whose owner has no
    /// gamepad and disabled `padd` is the ordinary case, which is why this is not a fault.
    Inactive,
    /// No such unit on this board — a release older than the one that added it.
    Absent,
    /// Could not ask: no systemd, or the query failed. Distinct from `Absent`, because "I do not
    /// know" must not read as "it is not installed".
    Unknown,
}

/// One daemon, as systemd and `/proc` describe it. Answer element for [`Call::SystemServices`].
///
/// **This exists to answer "which version is actually running", which nothing else could.**
/// `updaterd`, `robotd` and `configd` report their build over their own sockets, so a running
/// daemon that did not restart into a new release is already visible for those three. `btd` and
/// `padd` cannot be asked, and the reason is not merely that they have no service socket — `padd`
/// does serve one, for [`method::PAD_INPUT`] and nothing else. It is that the process which needs
/// interrogating is by definition the *old* one, which cannot have learned a new way to answer,
/// whatever socket it is holding.
///
/// So it is read from outside the process: systemd knows the PID, and `/proc/<pid>/exe` resolves to
/// the real path the binary was executed from. Since a release installs to `…/releases/<version>/`
/// and the unit points at a `current` symlink, that path names the release the process is running —
/// including when it is not the installed one, which is the whole question.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ServiceUnit {
    /// The systemd unit, e.g. `btd.service`.
    pub unit: String,
    pub state: UnitState,
    /// What the running process published about itself, or `None` when it published nothing —
    /// stopped, or a build too old to publish. [`UnitState`] tells those apart.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub identity: Option<Identity>,
}

/// Which unit's journal to read, and how much of it. Parameters of [`Call::SystemLogs`].
///
/// **A unit name, not a filter expression.** The service picks from a fixed list and refuses
/// anything else, because this call is reachable from a phone in radio range and `journalctl`
/// arguments are not a language to hand such a peer. What that costs is `-g`, `--since` and
/// several other things a person with a shell would reach for; what it buys is that the worst a
/// client can ask for is the tail of a daemon this project ships.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LogsParams {
    /// `robotd` or `robotd.service` — the service resolves either. See `configd::logs` for the
    /// units it will read.
    pub unit: String,
    /// How many lines from the end. Clamped to [`MAX_LOG_LINES`], and the byte budget below
    /// usually binds first.
    pub lines: usize,
    /// Which boot: `0` is the current one, `-1` the one before it, and so on backwards.
    ///
    /// Negative rather than an index because that is the question — "what did it say before it
    /// restarted" — and because it is `journalctl -b`'s own convention, so the answer to "which
    /// boot did I just read" is the same number in both places.
    pub boot: i32,
}

/// Ceiling on [`LogsParams::lines`], applied by the service rather than trusted from the caller.
pub const MAX_LOG_LINES: usize = 500;

/// Ceiling on the serialised `lines` array, in bytes.
///
/// **This exists because of the transport, and it is the binding limit in practice.** BLE
/// reassembles a reply into one line, and the client's buffer for that is bounded — a peer that
/// never sends a newline must not be able to grow it without limit. 48 KiB leaves the rest of a
/// JSON-RPC envelope room inside a 64 KiB client buffer, and at a typical ATT MTU it is already
/// several seconds on the air, which is the other reason not to raise it.
///
/// The service drops the *oldest* lines to fit and says it did, because the newest are the ones
/// somebody asked for.
pub const MAX_LOG_BYTES: usize = 48 * 1024;

/// Answer to [`Call::SystemLogs`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct LogsResult {
    /// The unit as systemd names it, so a caller that typed `robotd` sees what it actually read.
    pub unit: String,
    /// Oldest first, the way a journal reads. No trailing newlines.
    ///
    /// **A line in `-- … --` is the robot's, not the journal's.** `journalctl` uses that shape
    /// for what it inserts rather than recorded (`-- Reboot --`, `-- No entries --`) and this
    /// borrows it for the one thing a tail cannot otherwise show: `-- new robotd process, pid
    /// 3227 --`, where the daemon restarted. A tail spanning an update carries two different
    /// builds' output, and nothing in the lines themselves says where one ends.
    pub lines: Vec<String>,
    /// Lines were dropped from the front to fit [`MAX_LOG_BYTES`]. Not an error — it is what
    /// asking for more than the radio can carry looks like, and a caller can say so.
    pub truncated: bool,
}

/// Answer to [`Call::PadStatus`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PadStatusResult {
    /// Every pad the robot is bonded to, connected first.
    pub pads: Vec<Pad>,
    pub driver: UnitState,
}

/// Why pairing a pad failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PadPairFailure {
    /// Nothing that looks like a gamepad turned up. Usually the pad is not in pairing mode — on an
    /// Xbox controller that is the sync button, and the light flashes fast rather than slow.
    NotFound,
    /// Several pads were in pairing mode, so the robot refused to guess. Retry with `mac`.
    Ambiguous,
    /// Found and then lost: it appeared in discovery but did not finish bonding in time.
    Timeout,
    /// No Bluetooth adapter. On this board `hci0` does not exist until roughly 73 seconds after
    /// power-on, so this is a real answer early in a boot and not necessarily broken hardware.
    NoAdapter,
    /// BlueZ refused the bond. The classic cause on this board is the `Privacy` setting in
    /// `/etc/bluetooth/main.conf` — see `configd::bluez` for which value and why.
    Rejected,
    Other,
}

/// Answer to [`Call::PadPair`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "outcome", rename_all = "snake_case")]
pub enum PadPairResult {
    Paired {
        pad: Pad,
    },
    Failed {
        reason: PadPairFailure,
        /// BlueZ's own words, for a support ticket. `reason` is what a client acts on.
        detail: Option<String>,
        /// For [`PadPairFailure::Ambiguous`]: the pads that were in pairing mode, so a client can
        /// show them and retry with [`PadPairParams::mac`] set to the one meant. Empty for every
        /// other reason.
        ///
        /// A list rather than `detail`'s prose because the next step needs the addresses: a
        /// refusal that only said "two pads" left a phone with nothing to offer but "switch one
        /// off", which is not an option when the other belongs to somebody across the room.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        candidates: Vec<Pad>,
    },
}

/// One entry in the skill table, as a client sees it and as it is written back.
///
/// **The same shape read and written**, so a client can list, change one field and send it back
/// without knowing which fields it is allowed to omit. Every optional one means "the default for
/// this", which is what an absent key in `[[policy.skill]]` means too.
#[derive(Debug, Clone, Default, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct SkillParams {
    /// What `robot.do` answers to. The key of the table: setting an existing name replaces it.
    pub name: String,
    /// The `.onnx`. Absent means the file this robot's own set ships under `<name>.onnx`, which
    /// is what makes overriding a built-in's *timing* possible without naming its file.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub path: Option<String>,
    /// Seconds it runs. Required for a skill this robot does not already have — a policy that
    /// holds until told otherwise has no length of its own and something must choose one.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub duration: Option<f64>,
    /// The twist fed to the network while it runs. Absent is all zeros, which is what a policy
    /// trained on `zero_command_padding` expects and what most one-shots want.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub command: Option<[f64; 3]>,
    /// The twist driven on the way back, for a policy that does not end itself. A manifest's
    /// `command.idle` is where this comes from when there is one.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub unwind: Option<[f64; 3]>,
    /// Seconds spent driving `unwind` before handing back to the gait.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub unwind_s: Option<f64>,
    /// Whether a request arriving while it runs starts another when this one finishes.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub chain: Option<bool>,
    /// Scales raw output into a joint offset, when this skill wants its own.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub action_scale: Option<f64>,
    /// Servo gain relative to the gait's, when this skill wants its own.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub gain_ratio: Option<f64>,
    /// The pose it starts from, and the only one the robot starts it in: `"standing"` or
    /// `"seated"`. Absent is standing on the way in and is what a standing skill answers; on a
    /// `robot.setSkill` for a skill that exists, absent keeps what it has.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub entry_pose: Option<String>,
    /// Read-only: whether config has an opinion about this skill, or it is one the release ships.
    /// Ignored on the way in — a client cannot make a built-in an override by saying so.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub overridden: bool,
    /// Read-only: why this entry is configured and not running — its file is gone, or is not a
    /// policy. Ignored on the way in, so a client can still edit an entry and send it back.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
}

/// Parameters for [`Call::RobotRemoveSkill`].
#[derive(Debug, Clone, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SkillNameParams {
    pub name: String,
}

/// Answer to [`Call::RobotSkills`].
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct SkillsResult {
    /// Every skill this robot has, in the order `robot.do` tries them.
    pub skills: Vec<SkillParams>,
    /// Names `robot.do` answers to that are **not** in the table above, because the daemon drives
    /// them itself — `ground_pick` writes a scripted phase, `sit_toggle` is latched. A client
    /// listing what a robot can do needs both, and neither can be edited here.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub built_in: Vec<String>,
}

/// Parameters for [`Call::RobotSetVolume`].
#[derive(Debug, Clone, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VolumeParams {
    /// Percent: 100 is the codec's full level, 0 mutes the speaker. Over 100 is refused.
    pub volume: u8,
}

/// Answer to [`Call::RobotVolume`] and [`Call::RobotSetVolume`]: the level as stored.
#[derive(Debug, Clone, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct VolumeResult {
    /// Percent, 0–100.
    pub volume: u8,
    /// Whether this board has a speaker mixer the level is written to — the Zero 3W HAT's
    /// AIC3104, or the beta and face boards' RK809. False on any other codec: the level is kept,
    /// and changes nothing it can hear.
    pub applies: bool,
}

/// Parameters for [`Call::PadBind`].
#[derive(Debug, Clone, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PadBindParams {
    /// `"a"`, `"b"`, `"x"`, `"y"`, `"lb"` or `"rb"`. A string for the reason a slot is one: a
    /// button this build does not have should be refused with the list of ones it does.
    pub button: String,
    /// Three states in one field, the same shape [`LoadPolicyParams`] uses for a path.
    ///
    /// - a name — run that skill;
    /// - `""` — the button does nothing, switched off on purpose;
    /// - absent — put it back to what this robot ships with.
    ///
    /// "Off" and "back to the default" are genuinely different wishes and a client needs both, so
    /// neither can be spelled the way the other is.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub skill: Option<String>,
}

/// Answer to [`Call::PadBindings`].
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct PadBindingsResult {
    /// One entry per bindable button, in the order a listing should show them.
    pub bindings: Vec<PadBinding>,
}

/// What one pad button runs.
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct PadBinding {
    pub button: String,
    /// Empty means switched off, which is not the same as a button this robot cannot bind — those
    /// are simply absent from the list.
    pub skill: String,
    /// Whether this differs from what the robot ships with, so a client can show what somebody
    /// changed without knowing the defaults itself.
    pub overridden: bool,
    /// Set when the bound name is not a skill this robot has: a button that will do nothing when
    /// pressed. Nothing else reports this, and pressing it is otherwise the only way to find out.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
}

/// Answer to [`Call::PadForget`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PadForgetResult {
    /// False when no such pad was bonded — not an error, and a client should not present it as
    /// one. Same contract as [`ForgetResult`].
    pub removed: bool,
}

// ── pad input, as the kernel delivers it ─────────────────────────────────────

/// How the cadence of raw pad reports is judged.
///
/// Shared so the live view in `robotctl monitor` and `scripts/pad-link-test.sh` reach the same
/// verdict about the same link: two tools that disagree about what counts as a stall are two tools
/// nobody can compare. The script keeps its own copies of these numbers deliberately — it is a
/// `/bin/sh` file that has to run on a board with none of this compiled — and names them there.
pub mod pad_link {
    /// Under this, a late report is invisible to whoever is driving. Over it, the robot feels
    /// sticky.
    pub const NOTABLE_MS: u64 = 100;

    /// Where `robotd` zeroes the velocity: the default of its `safety.deadman_ms`. A gap past this
    /// is not a latency complaint, it is the robot stopping.
    pub const DEADMAN_MS: u64 = 500;

    /// Past this, silence is the operator rather than the radio.
    ///
    /// An evdev device sends nothing while nothing moves, so a pad at rest is indistinguishable
    /// from a link that has stopped delivering — except by duration. A link silent this long would
    /// have hit its supervision timeout and dropped, and a drop is visible on its own. Counting
    /// quiet as a stall is how the first real measurement of this robot reported a 75-second
    /// breach of the deadman on a link that never faltered.
    pub const IDLE_MS: u64 = 5000;
}

/// The pad's input device, as the kernel describes it.
///
/// Sent when a subscriber attaches and again whenever the device changes, because every number in
/// a [`PadFrame`] is meaningless without it: `ABS_X = 1583` is a stick position only once you know
/// the axis runs −32768..32767 on this pad and 0..65535 on the next one.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PadInputDevice {
    /// As the pad calls itself: "Xbox Wireless Controller".
    pub name: String,
    /// The event node being read, `/dev/input/event5`.
    ///
    /// Worth reporting because it *changes*: a pad that drops and comes back is often a different
    /// number, and one stale path in a log is how two sessions get read as one.
    pub node: String,
    /// The pad's address, as the kernel has it. This is what ties a report stream to a `btmon`
    /// capture of the same link.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub unique: Option<String>,
    /// `0x0005` for Bluetooth, `0x0003` for USB — [`Self::over_bluetooth`].
    pub bus: u16,
    pub vendor: u16,
    pub product: u16,
    /// Every absolute axis the device declares, with the range its values live in.
    pub axes: Vec<PadAxis>,
    /// Every button it declares. The whole list, not the ones this build has a use for: a pad
    /// whose Start does nothing is a pad someone needs to see the raw code of.
    pub buttons: Vec<PadKey>,
}

impl PadInputDevice {
    /// Bus id of a Bluetooth device, from `linux/input.h`.
    pub const BUS_BLUETOOTH: u16 = 0x0005;
    /// Bus id of a USB device.
    pub const BUS_USB: u16 = 0x0003;

    /// Is this pad on the radio at all?
    ///
    /// A pad on a cable has no link to measure, and saying so beats reporting a flawless one —
    /// `pad-link-test.sh` refuses to run in that case for the same reason.
    pub fn over_bluetooth(&self) -> bool {
        self.bus == Self::BUS_BLUETOOTH
    }
}

/// One absolute axis, with the range and the noise floor the driver claims for it.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PadAxis {
    /// The evdev code: `ABS_X` is 0.
    pub code: u16,
    /// `ABS_X`, as `linux/input-event-codes.h` spells it.
    pub name: String,
    pub min: i32,
    pub max: i32,
    /// The driver's own dead zone for this axis, in axis units.
    ///
    /// A *hardware* claim about where centre stops being centre, and worth having next to the
    /// live value: a stick whose rest position sits outside it is a stick that will creep,
    /// whatever `padd`'s own `--deadzone` then does about it.
    pub flat: i32,
    /// Changes smaller than this the driver considers noise.
    pub fuzz: i32,
    /// Where the axis was when the device was described, so a subscriber starts with the whole
    /// picture rather than with whatever moves first.
    pub value: i32,
}

/// One button, and whether it was held when the device was described.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PadKey {
    /// The evdev code: `BTN_SOUTH` is 0x130.
    pub code: u16,
    pub name: String,
    pub pressed: bool,
}

/// What arrives on a [`method::PAD_INPUT`] subscription.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "report", rename_all = "snake_case")]
pub enum PadReport {
    /// A pad's event node is open and reports are coming. Sent on subscribing if a pad is already
    /// connected, and again each time one appears, so a subscriber has one code path for "already
    /// there" and "turned up later".
    Attached { device: Box<PadInputDevice> },
    /// One report, as the kernel framed it.
    Frame(PadFrame),
    /// The node closed: the pad dropped, was switched off, or `padd` stopped reading it.
    Detached {
        /// Why, in `padd`'s words. Not a code — nothing acts on this, and the honest answer is
        /// usually an errno the operator wants verbatim.
        why: String,
    },
    /// The pad has an inertial unit and its node is open. Sent on subscribing if one is already
    /// being read, and again each time one appears — the same one code path as `Attached`.
    ///
    /// Independent of `Attached`: the IMU is a second evdev device with a life of its own, and a
    /// pad without one simply never sends this. Everything in a [`PadImuSample`] is read against
    /// the device here.
    ImuAttached { device: Box<PadImuDevice> },
    /// Inertial samples, as many as the kernel handed over in one read — see [`PadImuBatch`].
    Imu(PadImuBatch),
    /// The IMU node closed.
    ImuDetached { why: String },
}

/// A pad's inertial unit, as the kernel describes it.
///
/// One device rather than six axes in [`PadInputDevice::axes`], because the kernel keeps them
/// apart: an accelerometer node carries `INPUT_PROP_ACCELEROMETER` and its `ABS_X..Z` are metres
/// per second squared, not a stick. Reading them as a stick is what gilrs would do, which is why
/// `padd` drives from the other node and this one is only ever tapped.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PadImuDevice {
    /// As the kernel names it: "Nintendo Switch Pro Controller IMU".
    pub name: String,
    /// The event node being read.
    pub node: String,
    /// Raw units per **g** on the accelerometer axes, from the driver's `resolution`. 4096 on
    /// `hid-nintendo`. Zero when the driver did not say, in which case the raw numbers are all a
    /// reader has.
    pub accel_per_g: i32,
    /// Raw units per **degree per second** on the gyro axes. 14247 on `hid-nintendo`.
    pub gyro_per_dps: i32,
    /// The accelerometer's full scale, raw units, so a reader can tell a clipped sample.
    pub accel_max: i32,
    /// The gyro's full scale, raw units.
    pub gyro_max: i32,
}

/// The inertial samples one read of the IMU node produced.
///
/// A batch rather than one sample per report, because of what a sample costs to send: at six
/// hundred a second, one JSON line and one socket write each was measured at 6.6% of a core on the
/// board (2026-09-09, `padd` with a subscriber, above its 1.6% idle). The kernel already groups
/// them — the clone packs three samples into every HID packet — so the tap sends what one `read`
/// returned, and the viewer takes them in order: measured at exactly three per batch, two hundred
/// batches a second, and 4.4% of a core. Nothing is summarised: every sample is here.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PadImuBatch {
    /// In the order the kernel delivered them, oldest first. Never empty on the wire.
    pub samples: Vec<PadImuSample>,
    /// Batches this subscriber missed because its own socket was behind, since the last one it did
    /// receive. Counted apart from [`PadFrame::socket_dropped`]: a dropped IMU batch says nothing
    /// about the stick reports.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub socket_dropped: u64,
}

/// One inertial sample: everything the IMU node delivered between two `SYN_REPORT`s.
///
/// Raw kernel units, deliberately — the tap hands out what the device said and the resolution to
/// read it with, and the conversion happens once, in the viewer. Six integers rather than a
/// `PadFrame`'s event list because this arrives at several hundred a second and every byte is
/// paid for on the board's CPU.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PadImuSample {
    /// Samples since this IMU attached, counted by `padd`. A hole is a batch this subscriber
    /// missed — [`PadImuBatch::socket_dropped`].
    pub seq: u64,
    /// The kernel's timestamp, microseconds since the epoch — the same clock and the same
    /// caveats as [`PadFrame::at_us`].
    pub at_us: u64,
    /// `ABS_X`, `ABS_Y`, `ABS_Z`: acceleration, including gravity. At rest on a table the axis
    /// pointing up reads about `+accel_per_g`.
    pub accel: [i32; 3],
    /// `ABS_RX`, `ABS_RY`, `ABS_RZ`: angular rate about the same three axes.
    pub gyro: [i32; 3],
}

/// One report from the pad: everything the kernel delivered between two `SYN_REPORT`s.
///
/// **The report, not the event, is the unit of a radio's cadence.** One flick of a stick is four
/// events in a single report, and counting events instead turns one late report into four.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PadFrame {
    /// Reports since this device attached, counted by `padd`.
    ///
    /// A hole in it means the *socket* fell behind — see [`Self::socket_dropped`]. A report the
    /// pad never sent leaves no hole at all, which is the whole difficulty of measuring this:
    /// absence is not an event, and only the clock can find it.
    pub seq: u64,
    /// The kernel's timestamp on the report, microseconds since the epoch.
    ///
    /// **Not the time `padd` read it.** `input_event.time` is stamped as the kernel takes the
    /// report off the transport, so a cadence measured from it is the pad's own and survives
    /// `padd` being scheduled late. It is also what lines this stream up against a `btmon`
    /// capture of the same seconds.
    pub at_us: u64,
    /// Microseconds since the previous report. Absent for the first one after attaching, where
    /// there is nothing to measure from.
    ///
    /// **Signed, because it can genuinely be negative.** `input_event.time` is `CLOCK_REALTIME`,
    /// which is the price of [`Self::at_us`] lining up with a `btmon` capture: a board with no RTC
    /// gets its clock stepped once its first NTP reply lands, and that step falls between two
    /// reports of a link that never faltered. A negative gap is that step, and reading it as a
    /// 40-year stall — or clamping it to zero and calling it the fastest report ever seen — are
    /// both worse than saying so.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub since_us: Option<i64>,
    /// Every event in the report, in the order the kernel delivered them.
    pub events: Vec<PadEvent>,
    /// `SYN_DROPPED` preceded this report: the kernel discarded events because **this reader**
    /// fell behind.
    ///
    /// It says nothing about the radio, and it makes [`Self::since_us`] here meaningless — the
    /// events that would have filled the gap were thrown away before anyone saw them.
    #[serde(default, skip_serializing_if = "not")]
    pub after_drop: bool,
    /// Reports this subscriber missed because its own socket was behind, since the last frame it
    /// did receive.
    ///
    /// A slow client and a stalled radio produce the same silence, and a debug view that cannot
    /// tell them apart is one that invents faults. `padd` never blocks its reader on a subscriber:
    /// it drops, counts, and says so here.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub socket_dropped: u64,
}

/// One evdev event, as it came off the device.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PadEvent {
    /// The evdev type, numerically: `EV_SYN` 0, `EV_KEY` 1, `EV_ABS` 3.
    pub kind: u16,
    pub code: u16,
    pub value: i32,
    /// `ABS_X`, `BTN_SOUTH`, `SYN_REPORT` — the name `linux/input-event-codes.h` gives this
    /// type/code pair, so a captured line reads without a lookup table beside it. Numeric for a
    /// code the kernel headers this was built against do not name.
    pub name: String,
}

impl PadEvent {
    /// `EV_SYN` — bookkeeping: the report boundary, and the dropped marker.
    pub const SYNCHRONIZATION: u16 = 0x00;
    /// `EV_KEY` — a button changed state.
    pub const KEY: u16 = 0x01;
    /// `EV_ABS` — an absolute axis moved.
    pub const ABSOLUTE: u16 = 0x03;

    /// Did an axis move? The value is then a position in that axis's own range — see
    /// [`PadAxis::min`] and [`PadAxis::max`], which is why it cannot be read without them.
    pub fn is_axis(&self) -> bool {
        self.kind == Self::ABSOLUTE
    }

    /// Did a button change? `value` is 0 for released and non-zero for held: 1 on a press and 2 on
    /// an autorepeat, which a pad does not send but a reader must not mistake for a release.
    pub fn is_button(&self) -> bool {
        self.kind == Self::KEY
    }
}

/// Answer to [`Call::PadInput`].
///
/// `accepted` is not "a pad is connected". A subscription with no pad is normal and is half the
/// point: `padd` runs from boot waiting for one, and watching for it to appear is exactly what
/// this stream is for. The pad, when there is one, arrives as [`PadReport::Attached`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PadInputResult {
    pub accepted: bool,
    /// Why not, when it was refused — a platform with no evdev to read.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
}

/// A pose in the map: metres, metres, radians. The map's frame is wherever its first stop was,
/// facing the way the robot faced then — a map has no north.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct MapPose {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}

/// Where the robot is in its map — [`method::MAP_STATE`], and the heart of [`MapStatusResult`].
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct MapState {
    /// `CLOCK_MONOTONIC` of the robot state this pose was computed from — the clock
    /// [`RobotState::t_ns`] uses.
    pub t_ns: u64,
    /// The pose, while the robot knows it. Absent while it is lost.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pose: Option<MapPose>,
    /// Why it does not know where it is: `boot` (it has not recognised anything since it started),
    /// `carried`, `bumped` (picked up for a moment — a stumble, the start of a fall — and looking
    /// nearby), `sat` (stood up, and checking it was not carried while seated), `fell`, or
    /// `contradiction` (what it sees stopped matching the map). Absent while it knows. A client
    /// should treat a word it does not know as "lost": the list grows.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lost: Option<String>,
    /// A stop is being collected: the robot is standing still and its views are going into the
    /// map. What makes the map grow — it maps only where it stops and looks.
    pub collecting: bool,
    /// Stops in the map proper.
    pub keyframes: u32,
}

/// Answer to [`Call::MapStatus`], and the first answer to [`Call::MapStream`].
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct MapStatusResult {
    pub state: MapState,
    /// Why it is not mapping at all: a `robotd` or `tofd` it cannot reach, a robot predating the
    /// telemetry the map needs. Absent while the inputs flow.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub unavailable: Option<String>,
    /// Loop closures and relocalizations since `mapd` started.
    pub loops: u32,
    pub relocalizations: u32,
    /// Stops kept apart from the map: made while lost and not yet recognised in it.
    pub island_keyframes: u32,
    /// Where the map is kept, and when it was last written there (seconds since the epoch).
    pub path: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub saved_at: Option<u64>,
}

/// Parameters of [`Call::MapGrid`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct MapGridParams {
    /// Cell size, metres. Absent is `mapd`'s default; it is clamped to what the map can carry.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub res_m: Option<f64>,
}

/// Answer to [`Call::MapGrid`]: the occupancy grid, as `mapd` renders it from its keyframes now.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct MapGridResult {
    pub res_m: f64,
    /// Map coordinates of the low corner of cell (0, 0).
    pub origin: [f64; 2],
    pub width: u32,
    pub height: u32,
    /// One character per cell, row-major from the lowest y: `?` unknown, `.` free, `#` occupied.
    /// Text rather than numbers because it is what a grid of three states is — a third of the
    /// bytes of a JSON array, and readable in a terminal.
    pub cells: String,
    /// Where each stop of the map was made.
    pub keyframes: Vec<MapPose>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pose: Option<MapPose>,
}

/// Answer to [`Call::MapWipe`].
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct MapWipeResult {
    /// Stops forgotten.
    pub keyframes: u32,
}

/// Answer to [`Call::TofStream`].
///
/// Describes the sensor rather than merely accepting, for the same reason
/// [`SubscribeResult`] names the policy: "subscribed" and "there is a sensor" are
/// different facts, and a viewer that cannot tell them apart shows an empty grid
/// for both a robot with no ToF fitted and one whose frames have not arrived yet.
///
/// Accepted with `sensor: None` is the ordinary state of a duck without the
/// sensor: `tofd` runs, the socket answers, and `unavailable` says why there is
/// nothing to show. The daemon keeps retrying, so a sensor fitted later needs no
/// reconnect — a fresh subscription will name it.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct TofStreamResult {
    pub accepted: bool,
    /// The sensor generation that answered, e.g. `VL53L8CX`. `None` when there is
    /// none — see `unavailable`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sensor: Option<String>,
    /// Why there is no sensor: not fitted, wrong generation, bus unreadable.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub unavailable: Option<String>,
    /// Frame geometry, so a viewer can lay out before the first frame lands.
    pub rows: u8,
    pub cols: u8,
    /// Ranging rate the sensor was started at, Hz.
    pub hz: u8,
}

/// One 8×8 depth frame — a [`method::TOF_FRAME`] notification.
///
/// **Millimetres and ST's raw status, not metres.** JSON has no NaN, so a
/// distance-only frame would have to encode "no measurement" as a magic number;
/// carrying the status byte instead keeps the sensor's own three-way answer
/// intact — a range, nothing in range, or a measurement that failed. The `tof`
/// crate's `Frame::zone` is the interpretation, and consumers should use it
/// rather than re-deriving the thresholds.
///
/// `distance_mm` and `status` are parallel and row-major, `rows × cols` long.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct TofFrame {
    /// Frames since this `tofd` started, so a consumer can see a gap it did not
    /// cause. Not a wall clock: `tofd` has no business publishing one.
    pub seq: u64,
    /// Microseconds since `tofd` started — the sender's monotonic clock, like
    /// [`PadFrame::at_us`].
    pub at_us: u64,
    /// `CLOCK_MONOTONIC` when the frame was read, nanoseconds — the clock
    /// [`RobotState::t_ns`] shares. Zero from a `tofd` predating it. (v24)
    #[serde(default)]
    pub t_ns: u64,
    pub rows: u8,
    pub cols: u8,
    pub distance_mm: Vec<i16>,
    pub status: Vec<u8>,
}

/// Answer to [`Call::HeadImuStream`]. Describes the head IMU rather than merely accepting, like
/// [`TofStreamResult`]: a duck without the sensor still gets `accepted` with `sensor: None`.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct HeadImuStreamResult {
    pub accepted: bool,
    /// The IMU that answered: `BMI088` (zero3) or `LSM6DSV16X` (beta). `None` when there is
    /// none — see `unavailable`, which also names the daemon to ask when it is not this one.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sensor: Option<String>,
    /// Why there is no IMU: not fitted, bus unreadable, chip-id mismatch.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub unavailable: Option<String>,
    /// Sample rate the reader runs at, Hz.
    pub hz: u8,
}

/// One head-IMU sample — a [`method::HEAD_IMU_FRAME`] notification.
///
/// Which chip and which daemon is the board's: on `zero3` the BMI088 on the HAT, read by `tofd`
/// (it owns that I²C bus) with a Madgwick fusion; on `beta` the face board's LSM6DSV16X, read by
/// `robotd`, its quaternion fused on the chip (SFLP game vector). On `beta` the values are in the
/// head's axes (x forward, y left, z up with the head level; `robotd` applies the chip's mount);
/// to place a sample in the trunk frame, rotate it by [`FramesState::head_imu`]. This is the head IMU, distinct from the body IMU
/// that [`RobotState::imu`] carries on the motor bus. Units: rad/s, m/s², unitless quaternion.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct HeadImuFrame {
    /// Samples since this `tofd` started — a consumer can see a gap it did not cause.
    pub seq: u64,
    /// Microseconds since `tofd` started (sender's monotonic clock, like [`TofFrame::at_us`]).
    pub at_us: u64,
    /// `CLOCK_MONOTONIC` when the sample was read, ns — the clock [`RobotState::t_ns`] shares.
    pub t_ns: u64,
    /// Angular velocity, rad/s, in the chip's own (tilted) sensor axes — NOT the head or
    /// camera frame. Combine with [`FramesState::head_imu`] (the sensor→trunk pose from the
    /// kinematics) to place it. See that field.
    pub gyro: [f32; 3],
    /// Specific force, m/s², the chip's sensor axes.
    pub accel: [f32; 3],
    /// Orientation, scalar-first `[w, x, y, z]`, sensor→world (gravity down, yaw
    /// arbitrary). The world here is the IMU's own; relate it to the trunk via the mount pose.
    pub quat: [f32; 4],
    /// Chip temperature, °C.
    pub temp_c: f32,
}

/// See [`method::ROBOT_CHORALE`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ChoraleParams {
    /// True starts listening for other ducks, false stops and falls silent. Idempotent both ways.
    pub active: bool,
    /// Pin which piece this robot picks when *it* conducts. `None` lets it choose. A follower
    /// sings what the conductor's beacon names regardless — an ensemble where everyone insists
    /// on their own song is not one — so to guarantee a piece, set it on every duck.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub piece: Option<u8>,
}

/// Answer to [`Call::RobotChoralePieces`].
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ChoralePieces {
    /// Built in first, then downloaded; each by id.
    pub pieces: Vec<ChoraleListed>,
}

/// One piece in [`ChoralePieces`].
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ChoraleListed {
    /// What [`ChoraleParams::piece`] takes. 128 and up for a downloaded piece, the same on every
    /// duck holding the same file.
    pub piece: u8,
    pub name: String,
    /// Whether it came from `chorale.download` rather than the build.
    pub downloaded: bool,
    /// The parts it has, low to high.
    pub parts: Vec<String>,
    pub bpm: f64,
    pub duration_s: f64,
}

/// Answer to [`Call::RobotChorale`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct ChoraleResult {
    pub accepted: bool,
    /// Why not — no voice, no radio, or the robot has not opted in.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
}

impl Default for ChoraleResult {
    fn default() -> Self {
        Self {
            accepted: true,
            reason: None,
        }
    }
}

/// What `robotd` wants on the air — a [`method::CHORALE_BEACON`] notification.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct ChoraleAdvertise {
    /// The beacon to broadcast, or `None` to take the advertisement down.
    ///
    /// Down matters as much as up: a second advertising instance halves the rate of the first, and
    /// `btd`'s front-door interval was tuned against measurements — so the beacon exists only while
    /// a chorale does.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub beacon: Option<ChoraleBeacon>,
    /// Whether to be listening for other ducks' beacons at all. Separate from `beacon` because a
    /// duck that has been asked to stop should stop scanning too, and a duck that is only listening
    /// still scans while advertising an idle beacon.
    pub listening: bool,
}

/// A beacon `btd` heard — a [`method::CHORALE_HEARD`] notification.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ChoraleHeard {
    pub beacon: ChoraleBeacon,
    /// Which radio it came from, as `btd` renders an address. An identity for de-duplication only.
    pub from: String,
    /// How long ago `btd` saw it, in microseconds.
    ///
    /// An age rather than a timestamp, and that is the whole reason this is usable for
    /// synchronisation: the two daemons share a machine but not an epoch, and an age survives the
    /// trip down a socket in a way a timestamp from another process's clock does not. `robotd`
    /// subtracts it from its own clock on arrival.
    pub age_us: u64,
    /// The signal's strength when it was heard, dBm, as BlueZ reported it: a rough nearness, for
    /// the duck's sense of who is close. Absent from an older `btd`. (v91)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rssi: Option<i16>,
}

/// The duck chorale's beacon: what one duck puts on the air so others can sing with it.
///
/// **A wire contract, and the only one that is not JSON.** Every other message in this crate rides
/// a socket; this one rides a BLE advertisement, because a chorale has to work between two robots
/// with no network between them and no clock in common. It lives here for the reason
/// `btd::adv`'s address layout lives in `btd` — one implementation of the layout, so the half that
/// broadcasts and the half that scans cannot disagree about it.
///
/// ## Why these four bytes and no more
///
/// The controller reports a 251-byte advertising budget, so this is small by choice rather than by
/// necessity: **every field is something several ducks have to agree about**, and the fewer of
/// those there are the fewer ways they can disagree. Notably absent is any kind of timestamp —
/// the arrival of a new [`ChoraleBeacon::beat`] *is* the downbeat, which is what lets a chorale
/// work with no shared clock at all.
///
/// Also absent is the robot's voice seed. Casting consumes a duck's pitch centre and nothing else
/// (`sounds::chorale::cast`), so that is what goes out — quantised to a byte — and the seed, which
/// is the robot's identity, stays at home.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ChoraleBeacon {
    /// Which piece is being sung, so a duck arriving late knows what to join. Zero means "willing,
    /// but nothing is being sung" — which is what a duck with `accept_chorale` on advertises while
    /// it waits for company.
    pub piece: u8,
    /// The beat the conductor is on, wrapping. A byte is about four minutes at a chorale tempo;
    /// the follower unwraps it (`sounds::chorale::beat::Follower`).
    pub beat: u8,
    /// The advertiser's own register — its pitch centre, quantised. All casting needs.
    pub register: u8,
    /// Tie-break and identity, derived from the seed rather than being it. Sixteen bits, and
    /// that width is load-bearing: this id is also how a duck recognises its *own* beacon
    /// reflected back, and how every duck merges sightings of the same peer. With one byte, a
    /// four-duck room collided a pair on the first day — the fourth duck rolled the
    /// conductor's byte, everyone merged the two into one duck, and it dropped the conductor's
    /// beacons as its own reflection and could never join.
    pub id: u16,
    /// Whose performance this is: the conducting duck's [`ChoraleBeacon::id`]. Equal to `id` on the
    /// conductor's own beacon; meaningless on an idle one.
    ///
    /// **Every singing duck says which performance it is in**, not just the conductor. That is what
    /// makes a chorale converge on a radio where discovery is slow and one-sided: a duck that has
    /// not yet found the conductor still finds *somebody* singing, and learns from them what is
    /// being sung, by whom, and where the beat is. Two performances in one room meet as soon as any
    /// duck of one hears any duck of the other, and the lower conductor id is the one that stays.
    #[serde(default)]
    pub conductor: u16,
    /// Which of the conductor's performances: bumped every time it starts a piece, wrapping.
    ///
    /// What tells "the conductor has moved on to the next piece" (or was restarted) from a duck still
    /// relaying the last one — the beat counter going backwards could not, once followers relay it.
    #[serde(default)]
    pub round: u8,
    /// Whether [`ChoraleBeacon::beat`] is a beat. Always on the conductor's beacon; on a follower's
    /// only once its phase lock has settled, because a relayed beat is only as good as the lock
    /// that produced it.
    #[serde(default)]
    pub timed: bool,
    /// Who is singing, in seating order — `(register, id)` per duck. Empty from a duck that is only
    /// listening. A follower relays the roster it last had from its performance.
    ///
    /// **This is what stops two ducks singing each other's part.** Seating depends on join order
    /// (`sounds::chorale::seat`), so a duck that seats itself from whatever it happened to hear
    /// disagrees with one that heard a different subset — and both then sing alto. The conductor
    /// keeps the roster and broadcasts it; everyone else replays `seat_all` over it. One source of
    /// truth, which is what a conductor is for.
    ///
    /// The whole beacon has to stay a *legacy* advertisement — 31 bytes of AD, of which this is 24 at
    /// most — or BlueZ switches the instance to extended PDUs, which a legacy scanner cannot see.
    pub roster: Vec<(u8, u16)>,
    /// For a downloaded piece ([`ChoraleBeacon::FIRST_DOWNLOADED`] and up), sixteen more bits of
    /// the file's hash, after the seven in [`ChoraleBeacon::piece`]. Zero, and not on the air, for
    /// anything else.
    ///
    /// **This is what stops two ducks singing two different songs together.** A downloaded
    /// piece's id is seven bits of a hash, so two different files from the Hub share an id one
    /// time in 128 — and a duck holding the other one would join and sing it in time with the
    /// conductor. With these, a follower joins only a file whose 23 bits match one it holds: one
    /// in eight million. Sent after the roster, so every beacon that is not a downloaded piece is
    /// byte for byte the layout before it (v76).
    #[serde(default)]
    pub piece_check: u16,
}

impl ChoraleBeacon {
    /// Bottom and top of the range [`ChoraleBeacon::register`] covers.
    ///
    /// Brackets the whole duck population — `sounds::Personality` clamps a pitch centre to
    /// 110–620 Hz — with margin at both ends, so neither the lowest nor the highest duck sits on a
    /// clamp. A byte over that span is ~2 Hz a step, a fortieth of a semitone at the bottom, far
    /// finer than casting looks at.
    pub const REGISTER_LOW_HZ: f64 = 100.0;
    pub const REGISTER_HIGH_HZ: f64 = 625.0;

    /// Hertz per step of [`ChoraleBeacon::register`].
    pub const REGISTER_STEP_HZ: f64 = (Self::REGISTER_HIGH_HZ - Self::REGISTER_LOW_HZ) / 255.0;

    /// The piece number that means "willing, but not singing".
    pub const IDLE: u8 = 0;

    /// Whether this is a duck that is only *here* — on the air for other ducks to know it is
    /// around, and not singing nor willing to (`[social] presence`). Said as an idle beacon with
    /// [`ChoraleBeacon::timed`] set, which an idle beacon never otherwise has: no layout change, and
    /// a chorale counts no such duck as a singer. (v91)
    pub fn present_only(&self) -> bool {
        self.piece == Self::IDLE && self.timed
    }

    /// Marks the payload as a chorale beacon rather than some other four bytes.
    ///
    /// The advertisement's service UUID already says "this is a duck", so this only has to separate
    /// *this* payload from the address field the other advertising instance carries — a scanner
    /// reading four bytes of IPv4 as a beacon would hear a beat in `192.168.1.42`.
    ///
    /// `0xC1` since the beacon grew a conductor, a round and the `timed` flag. The first layout was
    /// `0xC0`; a duck running it reads this as somebody else's advertisement and ignores it, which
    /// is the right failure for two ducks that cannot sing together.
    pub const TAG: u8 = 0xC1;

    /// The first piece id that is a download rather than built in — and so carries a
    /// [`ChoraleBeacon::piece_check`]. `sounds::chorale::library::FIRST_DOWNLOADED`.
    pub const FIRST_DOWNLOADED: u8 = 128;

    /// The flag in the roster-count byte that carries [`ChoraleBeacon::timed`].
    const TIMED: u8 = 0x80;

    /// Quantise a pitch centre into [`ChoraleBeacon::register`].
    pub fn quantise_register(pitch_center_hz: f64) -> u8 {
        ((pitch_center_hz - Self::REGISTER_LOW_HZ) / Self::REGISTER_STEP_HZ)
            .round()
            .clamp(0.0, 255.0) as u8
    }

    /// The pitch centre this register stands for.
    pub fn pitch_center_hz(&self) -> f64 {
        Self::REGISTER_LOW_HZ + f64::from(self.register) * Self::REGISTER_STEP_HZ
    }

    /// Whether this beacon says a piece is under way.
    pub fn singing(&self) -> bool {
        self.piece != Self::IDLE
    }

    /// The most ducks a roster carries, and so the most that can sing together.
    ///
    /// Four, because the piece has four parts. A fifth duck in the room keeps listening rather than
    /// joining: `sounds::chorale::seat` can double a part, but nothing seats a fifth duck over the
    /// radio, and a beacon is not the place to describe a choir. If doubling is ever wanted on
    /// hardware, this and the roster guard in `robotd`'s chorale are the two places that cap it.
    pub const MAX_ROSTER: usize = 4;

    /// Whether this beacon's piece is a download, and so carries a [`ChoraleBeacon::piece_check`].
    pub fn downloaded(&self) -> bool {
        self.piece >= Self::FIRST_DOWNLOADED
    }

    /// The manufacturer-data payload: tag, the fixed fields, then the roster length (with the
    /// `timed` flag in its top bit) and its entries, then — for a downloaded piece only — the
    /// piece check. Ids and the check are big-endian u16 — see [`ChoraleBeacon::id`] for why ids
    /// grew.
    pub fn to_bytes(&self) -> Vec<u8> {
        let roster = &self.roster[..self.roster.len().min(Self::MAX_ROSTER)];
        let mut bytes = vec![Self::TAG, self.piece, self.beat, self.register];
        bytes.extend(self.id.to_be_bytes());
        bytes.extend(self.conductor.to_be_bytes());
        bytes.push(self.round);
        bytes.push(roster.len() as u8 | if self.timed { Self::TIMED } else { 0 });
        for (register, id) in roster {
            bytes.push(*register);
            bytes.extend(id.to_be_bytes());
        }
        if self.downloaded() {
            bytes.extend(self.piece_check.to_be_bytes());
        }
        bytes
    }

    /// Read a beacon out of a manufacturer-data payload.
    ///
    /// `None` for anything that is not exactly this layout, length included. The company id these
    /// ride under is `0xFFFF`, the SIG's testing id that anyone may use, so a payload of the wrong
    /// shape is somebody else's advertisement and not a malformed one of ours — which is also why
    /// a *longer* payload is rejected rather than read leniently: a future beacon with more in it
    /// is not this one.
    pub fn from_bytes(bytes: &[u8]) -> Option<Self> {
        let [
            Self::TAG,
            piece,
            beat,
            register,
            id_hi,
            id_lo,
            conductor_hi,
            conductor_lo,
            round,
            count,
            rest @ ..,
        ] = bytes
        else {
            return None;
        };
        let timed = count & Self::TIMED != 0;
        let count = usize::from(count & !Self::TIMED);
        // A downloaded piece always carries its check, and nothing else does: the length is exact
        // either way.
        let check_len = if *piece >= Self::FIRST_DOWNLOADED {
            2
        } else {
            0
        };
        if count > Self::MAX_ROSTER || rest.len() != count * 3 + check_len {
            return None;
        }
        let (rest, check) = rest.split_at(count * 3);
        let piece_check = match check {
            [hi, lo] => u16::from_be_bytes([*hi, *lo]),
            _ => 0,
        };
        Some(Self {
            piece: *piece,
            beat: *beat,
            register: *register,
            id: u16::from_be_bytes([*id_hi, *id_lo]),
            conductor: u16::from_be_bytes([*conductor_hi, *conductor_lo]),
            round: *round,
            timed,
            roster: rest
                .as_chunks::<3>()
                .0
                .iter()
                .map(|entry| (entry[0], u16::from_be_bytes([entry[1], entry[2]])))
                .collect(),
            piece_check,
        })
    }

    /// This duck's index in the roster, if it is in there — which is how it learns its part.
    pub fn seat_of(&self, register: u8, id: u16) -> Option<usize> {
        self.roster
            .iter()
            .position(|(r, i)| *r == register && *i == id)
    }

    /// The roster's registers as pitch centres, for `sounds::chorale::seat_all`.
    pub fn roster_registers(&self) -> Vec<f64> {
        self.roster
            .iter()
            .map(|(register, _)| {
                Self::REGISTER_LOW_HZ + f64::from(*register) * Self::REGISTER_STEP_HZ
            })
            .collect()
    }
}

/// `skip_serializing_if` for a `bool` that is false by default.
fn not(b: &bool) -> bool {
    !*b
}

/// `skip_serializing_if` for a counter that is zero on every healthy frame.
fn is_zero(n: &u64) -> bool {
    *n == 0
}

/// Re-exported so consumers spell version types with the *same* `semver` this crate
/// compiled against. Without it, a crate depending on `semver` separately can end up with
/// two incompatible copies of `Version` and a type error that reads as nonsense.
pub use semver;

// ── build identity ───────────────────────────────────────────────────────────

/// What a binary reports about itself: version, source revision, build time.
///
/// Lives here so every service answers "what was running when this happened?" the same
/// way. A version number alone does not answer it — two builds of `0.2.0` from different
/// commits are otherwise indistinguishable.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct BuildInfo {
    /// Crate version. All workspace crates share one version line because they ship in one
    /// artifact.
    pub version: &'static str,
    /// Git SHA, or `None` for a build that did not come from CI.
    ///
    /// Read from `DUCK_REVISION` **at compile time**: a shipped robot has no git
    /// repository. CI sets it; a laptop build honestly reports that it does not know.
    pub revision: Option<&'static str>,
    /// RFC 3339 build timestamp from `DUCK_BUILD_TIME`, or `None` locally.
    pub built_at: Option<&'static str>,
}

impl std::fmt::Display for BuildInfo {
    /// One line, greppable, and explicit about what is unknown — a support log that simply
    /// lacks a revision is ambiguous between "local build" and "we forgot to log it".
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}", self.version)?;
        match self.revision {
            Some(rev) => write!(f, " (rev {rev}")?,
            None => write!(f, " (rev unknown, not a CI build")?,
        }
        match self.built_at {
            Some(at) => write!(f, ", built {at})"),
            None => write!(f, ")"),
        }
    }
}

/// Build identity of the **calling crate**.
///
/// A macro rather than a function because `env!` must expand in the caller: called from a
/// function here it would report this crate's version for everyone.
#[macro_export]
macro_rules! build_info {
    () => {
        $crate::BuildInfo {
            version: env!("CARGO_PKG_VERSION"),
            revision: option_env!("DUCK_REVISION"),
            built_at: option_env!("DUCK_BUILD_TIME"),
        }
    };
}

/// The release a binary at this path was installed as.
///
/// Matches the layout rather than a configured root: any path with a `releases/<version>/` in it
/// yields that version. The root is `updater.toml`'s to choose, and hardcoding a copy of it here is
/// how the two drift apart. Here rather than in one daemon so that `configd`, `updaterd` and
/// `robotctl` cannot come to disagree about what a release path means.
///
/// A path with no such component is not an error — a hand-built binary run from a developer's home
/// directory is a normal thing on a dev board, and the full path is reported alongside.
pub fn release_from_path(path: &str) -> Option<semver::Version> {
    let path = path.strip_suffix(" (deleted)").unwrap_or(path);
    let mut parts = path.split('/');
    while let Some(part) = parts.next() {
        if part == "releases"
            && let Some(version) = parts.next()
            && let Ok(version) = semver::Version::parse(version)
        {
            return Some(version);
        }
    }
    None
}

/// What a daemon says it is, published by the process itself at startup.
///
/// **Self-published, which is the whole design.** The alternative was reading `/proc/<pid>/exe` from
/// outside, and that was chosen for a bad reason: that an *old* daemon could not have learned to
/// publish anything. Designing around that bought a worse answer. A path names a release directory;
/// a process knows its own version, its own git revision and its own exe — and it can read
/// `/proc/self/exe` with no privilege at all, where reading another user's needs root.
///
/// So the two builds of `0.4.0` a dev channel produces are told apart here by `revision`, the field
/// that actually differs, rather than inferred from a directory name that happens to embed it. A
/// daemon too old to publish has no file and reports as `unknown`, which is honest — an inferred
/// release reads as authoritative.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Identity {
    pub service: String,
    /// Crate version, compiled in. Shared across the workspace, so not enough on its own.
    pub version: String,
    /// Git SHA, compiled in from `DUCK_REVISION`. `None` for a build that did not come from CI.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub revision: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub built_at: Option<String>,
    /// The resolved path this process was launched from, via `/proc/self/exe` — so it names the
    /// release directory even though the unit points at the `current` symlink.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub exe: Option<String>,
    pub pid: u32,
}

impl Identity {
    /// The release this process was installed as, when its path names one.
    pub fn release(&self) -> Option<semver::Version> {
        release_from_path(self.exe.as_deref()?)
    }
}

/// Write this process's identity where anything can read it.
///
/// Never fatal and never allowed to stop a daemon starting: a robot that would not come up because
/// it could not describe itself is a worse failure than one that cannot say what it is. The
/// directory is created if missing so a hand-run binary on a dev board still publishes; on the board
/// it is already there, made by `RuntimeDirectory=`.
pub fn publish_identity(service: &str, build: BuildInfo) -> Result<(), String> {
    let identity = Identity {
        service: service.to_owned(),
        version: build.version.to_owned(),
        revision: build.revision.map(str::to_owned),
        built_at: build.built_at.map(str::to_owned),
        exe: std::env::current_exe()
            .ok()
            .map(|path| path.display().to_string()),
        pid: std::process::id(),
    };

    let path = identity_path(service);
    if let Some(parent) = path.parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    let mut json = serde_json::to_vec(&identity).map_err(|e| e.to_string())?;
    json.push(b'\n');
    std::fs::write(&path, json).map_err(|e| format!("{}: {e}", path.display()))
}

/// What `mediad`'s capture path is doing, published for `robotctl` to read.
///
/// A file rather than a query, for the same reason [`Identity`] is one: it needs no socket, no
/// privilege and no protocol version, and it answers just as well when the daemon has stopped
/// (systemd removes the runtime directory with the unit, so absence means "not running").
///
/// `mediad` is not a request/response service — it routes calls upstream rather than answering
/// them — so adding a served call for this would mean giving it a socket it otherwise has no use
/// for. If a WebRTC peer ever needs these numbers, that is the moment to reconsider.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct CameraStats {
    /// Measured delivery rate at the pad before the tee, frames per second.
    ///
    /// Measured *there* on purpose: every other place in that pipeline sits behind something that
    /// drops — a leaky queue, the encoder's queue, a `videorate drop-only` — and reporting one of
    /// those as the capture rate is a mistake this project has already made four times.
    pub fps: f64,
    /// What was asked for, so a reader can judge `fps` without knowing the configuration.
    pub target_fps: u32,
    pub width: u32,
    pub height: u32,
    /// GStreamer format name of what the capture path emits, e.g. `UYVY`.
    pub format: String,
    /// Frames delivered since start.
    pub frames: u64,
    /// Frames the *driver* captured and we never saw, counted from gaps in the sequence number
    /// `v4l2src` leaves in each buffer's offset. Distinct from frames dropped downstream by our
    /// own queues, which is a choice rather than a fault.
    pub dropped: u64,
    /// WebRTC peers currently being encoded for. Zero is normal — nothing encodes until someone
    /// connects.
    pub consumers: u32,
}

/// Where `mediad` publishes [`CameraStats`].
fn camera_stats_path() -> std::path::PathBuf {
    std::path::PathBuf::from("/run/mediad/camera.json")
}

/// Publish [`CameraStats`]. Never fatal: a robot that cannot describe its camera still has one.
pub fn publish_camera_stats(stats: &CameraStats) -> Result<(), String> {
    publish_camera_stats_at(&camera_stats_path(), stats)
}

/// [`publish_camera_stats`] at `path`.
///
/// Written aside and renamed into place, because [`read_webrtc_peers`] gates an OS update on this
/// file and a reader catching it half-written would read "nobody is connected".
fn publish_camera_stats_at(path: &std::path::Path, stats: &CameraStats) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    let mut json = serde_json::to_vec(stats).map_err(|e| e.to_string())?;
    json.push(b'\n');
    let aside = path.with_extension("json.new");
    std::fs::write(&aside, json).map_err(|e| format!("{}: {e}", aside.display()))?;
    std::fs::rename(&aside, path).map_err(|e| format!("{}: {e}", path.display()))
}

/// How old [`CameraStats`] may be and still count as `mediad`'s answer. It is rewritten every
/// second while the camera delivers frames, so this is several missed rewrites.
pub const CAMERA_STATS_MAX_AGE: std::time::Duration = std::time::Duration::from_secs(5);

/// How many WebRTC peers `mediad` is serving right now, or `None` when it is not saying.
///
/// The one answer to "is someone on a call with this robot?". `updaterd`'s preflight asks it
/// before an update that would drop the call, and `mediad` asks it to tell a session that is
/// alone from one with company (`updater-design.md` §7.2).
///
/// `None` — `mediad` stopped, no camera, a file older than [`CAMERA_STATS_MAX_AGE`] — is for the
/// caller to read, and the updater reads it as nobody: its check is a courtesy and must never be
/// the reason a recovery update is refused.
pub fn read_webrtc_peers() -> Option<u32> {
    webrtc_peers_at(&camera_stats_path(), std::time::SystemTime::now())
}

fn webrtc_peers_at(path: &std::path::Path, now: std::time::SystemTime) -> Option<u32> {
    if camera_stats_age_at(path, now)? > CAMERA_STATS_MAX_AGE {
        return None;
    }
    let stats: CameraStats = serde_json::from_slice(&std::fs::read(path).ok()?).ok()?;
    Some(stats.consumers)
}

/// What `mediad` published about its camera, or `None` — not running, or no camera.
///
/// Not aged: the file is only rewritten while frames arrive, so a camera that has stopped leaves
/// its last rate behind. [`camera_stats_age`] is how a reader tells the two apart.
pub fn read_camera_stats() -> Option<CameraStats> {
    serde_json::from_slice(&std::fs::read(camera_stats_path()).ok()?).ok()
}

/// How long ago `mediad` last rewrote [`CameraStats`], or `None` when there is no file.
///
/// Past [`CAMERA_STATS_MAX_AGE`] the camera has stopped delivering frames, whatever the file's
/// `fps` says. A file from the future — a clock that stepped — reads as fresh.
pub fn camera_stats_age() -> Option<std::time::Duration> {
    camera_stats_age_at(&camera_stats_path(), std::time::SystemTime::now())
}

/// [`camera_stats_age`] for the file at `path`, as of `now`. The one place the clock-step rule
/// lives: a file from the future is a clock that stepped, not a fresh answer, and either way it is
/// not old — so it reads as age zero.
fn camera_stats_age_at(
    path: &std::path::Path,
    now: std::time::SystemTime,
) -> Option<std::time::Duration> {
    let modified = std::fs::metadata(path).and_then(|m| m.modified()).ok()?;
    Some(now.duration_since(modified).unwrap_or_default())
}

/// What `mediad`'s relay is doing with the rendezvous service, published for `robotctl` to read.
///
/// A file for [`CameraStats`]' reasons. It exists because "is my robot in the central's list, and
/// under which account" had no answer short of reading `mediad`'s journal — and the usual wrong
/// answer is a robot registered perfectly well under an account other than the one looking.
///
/// Times are Unix seconds on the robot's clock, which is the clock `robotctl` reads them against.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct RemoteStatus {
    /// The service's base URL, so a reader can tell the shipped rendezvous from a test one.
    pub service: String,
    /// When [`RemoteStatus::link`] last changed *kind* — a heartbeat does not move it.
    pub since: i64,
    #[serde(flatten)]
    pub link: RemoteLink,
}

/// Where the relay is in its loop, with only the facts each state has.
///
/// An enum with data rather than a state plus optional fields, so a registration without a peer id,
/// or a retry without a reason, cannot be written.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(tag = "state", rename_all = "snake_case")]
pub enum RemoteLink {
    /// No account token on disk: reachable on its own network only. The ordinary state of a robot
    /// nobody has signed in.
    SignedOut,
    /// A token, and a connection being opened with it.
    Connecting,
    /// In the service's listing.
    #[serde(rename_all = "camelCase")]
    Registered {
        /// The account the service resolved the token to — the one whose robot list this robot is
        /// in. `None` when the welcome did not say.
        account: Option<String>,
        peer_id: String,
        /// The last lease refresh the service accepted. A value that stops moving is a relay that
        /// has stopped, whatever `state` says.
        last_heartbeat: i64,
    },
    /// The service refused the token. A new login is what fixes it; the relay waits for one.
    Refused,
    /// The last connection ended and another is coming.
    Retrying { reason: String },
}

/// Where `mediad` publishes [`RemoteStatus`].
pub fn remote_status_path() -> std::path::PathBuf {
    std::path::PathBuf::from("/run/mediad/remote.json")
}

/// Publish [`RemoteStatus`] at `path`. Never fatal: a robot that cannot describe its connection is
/// still connected.
pub fn publish_remote_status(path: &std::path::Path, status: &RemoteStatus) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    let mut json = serde_json::to_vec(status).map_err(|e| e.to_string())?;
    json.push(b'\n');
    std::fs::write(path, json).map_err(|e| format!("{}: {e}", path.display()))
}

/// What `mediad` published about its relay, or `None` — not running, `--no-remote`, or too old.
pub fn read_remote_status() -> Option<RemoteStatus> {
    serde_json::from_slice(&std::fs::read(remote_status_path()).ok()?).ok()
}

/// What one daemon published, or `None` if it published nothing.
///
/// `None` covers both "not running" — systemd removes the directory with the unit — and "too old to
/// publish". Those are told apart by the unit's state, a separate question with a separate answer.
pub fn read_identity(service: &str) -> Option<Identity> {
    let json = std::fs::read(identity_path(service)).ok()?;
    serde_json::from_slice(&json).ok()
}

/// The first line a daemon writes: its own identity.
///
/// At `warn` so it survives `RUST_LOG=warn` on a long-running board (`architecture.md` §8.1) —
/// identifying the running build is not a debug-level concern. `exe` earns its place by naming the
/// release directory the process was actually launched from, which is the difference between "the
/// update worked" and "the symlink moved but systemd is still running the old path".
///
/// **Here rather than copied into each daemon, which is where it started.** Four of the five had an
/// identical private copy and `padd` had none, so `padd` was the one daemon whose journal could not
/// answer which build was running — discovered while chasing exactly that question. A shared
/// definition makes the next daemon's omission a missing call rather than a missing idea.
///
/// A macro, not a function, because [`build_info!`] reads `CARGO_PKG_VERSION` and `DUCK_REVISION`
/// through `env!` at the *call site*: a function here would report this crate's version for
/// everyone. It also keeps `tracing` out of this crate's dependencies, which are deliberately serde
/// and semver and nothing else — the expansion happens where `tracing` already is.
#[macro_export]
macro_rules! log_startup_identity {
    ($service:expr) => {{
        if let Err(e) = $crate::publish_identity($service, $crate::build_info!()) {
            // A warning: `robotctl health` will say `unknown` for this daemon, which is a worse
            // report rather than a broken robot.
            tracing::warn!(error = %e, "could not publish this process's identity");
        }
        tracing::warn!(
            service = $service,
            build = %$crate::build_info!(),
            exe = %std::env::current_exe()
                .map(|path| path.display().to_string())
                .unwrap_or_else(|_| "unknown".to_owned()),
            pid = std::process::id(),
            "starting"
        )
    }};
}

/// The clocks every daemon stamps with, so no two of them disagree about which clock
/// "monotonic" means. Nanoseconds. `monotonic` is `CLOCK_MONOTONIC` — what
/// [`RobotState::t_ns`] and [`TofFrame::t_ns`] carry; `realtime` is `CLOCK_REALTIME`, the
/// clock RTCP sender reports are stated in, read together in `media.video` so a peer can
/// relate the two. Unix only: no daemon runs anywhere else.
#[cfg(unix)]
pub mod clock {
    fn read(clock: libc::clockid_t) -> u64 {
        let mut ts = libc::timespec {
            tv_sec: 0,
            tv_nsec: 0,
        };
        // SAFETY: `ts` is a valid, writable timespec and the clock ids are the constants libc
        // exports for this platform.
        let rc = unsafe { libc::clock_gettime(clock, &mut ts) };
        debug_assert_eq!(rc, 0, "clock_gettime failed");
        (ts.tv_sec as u64) * 1_000_000_000 + ts.tv_nsec as u64
    }

    /// `CLOCK_MONOTONIC`, nanoseconds.
    pub fn monotonic_ns() -> u64 {
        read(libc::CLOCK_MONOTONIC)
    }

    /// `CLOCK_REALTIME`, nanoseconds since the Unix epoch.
    pub fn realtime_ns() -> u64 {
        read(libc::CLOCK_REALTIME)
    }

    #[cfg(test)]
    mod tests {
        #[test]
        fn monotonic_advances_and_realtime_is_this_century() {
            let a = super::monotonic_ns();
            let b = super::monotonic_ns();
            assert!(b >= a);
            assert!(super::realtime_ns() > 1_600_000_000_000_000_000);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::test_support::every_call;
    use super::*;

    /// `candidates` is v51's, so both directions of a mixed install must still parse: a refusal
    /// from an older `configd` has no such key, and one that has nothing to list must not grow
    /// one — an older client parses the same bytes it always did.
    #[test]
    fn a_pad_refusal_without_candidates_reads_and_writes_as_before() {
        let old =
            r#"{"outcome":"failed","reason":"ambiguous","detail":"2 pads are in pairing mode"}"#;
        let parsed: PadPairResult = serde_json::from_str(old).expect("an older configd's refusal");
        assert!(matches!(
            &parsed,
            PadPairResult::Failed { reason: PadPairFailure::Ambiguous, candidates, .. }
                if candidates.is_empty()
        ));
        assert_eq!(serde_json::to_string(&parsed).unwrap(), old);
    }

    fn camera_stats(consumers: u32) -> CameraStats {
        CameraStats {
            fps: 30.0,
            target_fps: 30,
            width: 1280,
            height: 720,
            format: "UYVY".into(),
            frames: 1,
            dropped: 0,
            consumers,
        }
    }

    /// How old the camera file is: nothing without one, measured from its mtime, and zero rather
    /// than an error when the clock has stepped back past it.
    #[test]
    fn camera_stats_age_is_measured_from_the_file() {
        let dir = tempfile::tempdir().expect("a temp dir");
        let path = dir.path().join("camera.json");
        let now = std::time::SystemTime::now();
        assert_eq!(camera_stats_age_at(&path, now), None, "no file, no age");

        publish_camera_stats_at(&path, &camera_stats(0)).unwrap();
        let modified = std::fs::metadata(&path).unwrap().modified().unwrap();

        let later = modified + CAMERA_STATS_MAX_AGE + std::time::Duration::from_secs(1);
        assert_eq!(
            camera_stats_age_at(&path, later),
            Some(CAMERA_STATS_MAX_AGE + std::time::Duration::from_secs(1)),
        );

        let earlier = modified - std::time::Duration::from_secs(60);
        assert_eq!(
            camera_stats_age_at(&path, earlier),
            Some(std::time::Duration::ZERO),
            "a clock that stepped back reads as fresh"
        );
    }

    /// The count an OS update is gated on: read back as written, and only while it is fresh.
    #[test]
    fn webrtc_peers_are_read_only_while_fresh() {
        let dir = tempfile::tempdir().expect("a temp dir");
        let path = dir.path().join("camera.json");
        let now = std::time::SystemTime::now();
        assert_eq!(webrtc_peers_at(&path, now), None, "no file is no answer");

        publish_camera_stats_at(&path, &camera_stats(2)).unwrap();
        assert_eq!(webrtc_peers_at(&path, now), Some(2));
        assert!(
            !path.with_extension("json.new").exists(),
            "renamed into place"
        );

        let later = now + CAMERA_STATS_MAX_AGE + std::time::Duration::from_secs(1);
        assert_eq!(
            webrtc_peers_at(&path, later),
            None,
            "a stopped writer is no answer"
        );

        std::fs::write(&path, b"{\"fps\":").unwrap();
        assert_eq!(
            webrtc_peers_at(&path, now),
            None,
            "a torn file is no answer"
        );
    }

    /// The path a release actually installs to, which is what makes "which version is running"
    /// answerable at all.
    #[test]
    fn a_release_path_names_its_version() {
        assert_eq!(
            release_from_path("/opt/robot/daemon/releases/0.4.0/bin/btd"),
            Some(semver::Version::parse("0.4.0").unwrap())
        );
    }

    /// A branch build, which is the case this was written against: the crate version says `0.4.0`
    /// for both the old binary and the new one, and **only the path tells them apart**.
    #[test]
    fn a_dev_release_keeps_the_suffix_that_distinguishes_it() {
        let version = release_from_path("/opt/robot/daemon/releases/0.4.0-dev.271.7610e6e/bin/btd");
        assert_eq!(
            version,
            Some(semver::Version::parse("0.4.0-dev.271.7610e6e").unwrap())
        );
        // And it must compare as older than the release it precedes, or "running an older build
        // than is installed" cannot be detected.
        assert!(version.unwrap() < semver::Version::parse("0.4.0").unwrap());
    }

    /// The sharpest case: the binary is gone from disk and the process is still running it. The
    /// version has to survive the marker the kernel appends, or the one report that proves a restart
    /// did not happen would say "unknown".
    #[test]
    fn a_deleted_binary_still_names_its_release() {
        assert_eq!(
            release_from_path("/opt/robot/daemon/releases/0.3.0/bin/padd (deleted)"),
            Some(semver::Version::parse("0.3.0").unwrap())
        );
    }

    /// A hand-built binary on a dev board is not a release and must not be forced into looking like
    /// one. The full path is reported instead, which is more use than a wrong version.
    #[test]
    fn a_binary_outside_the_layout_has_no_release() {
        assert_eq!(
            release_from_path("/home/pierre/duck/target/debug/btd"),
            None
        );
        // A `releases` component whose child is not a version is not a release either.
        assert_eq!(release_from_path("/srv/releases/nightly/bin/btd"), None);
    }

    /// The whole mechanism, over a real file: a process publishes what it is, and a reader gets it
    /// back — including the release, derived from the exe path rather than stored twice.
    ///
    /// Round-tripped through `serde` in both directions on purpose. The published file is read by a
    /// *different build* than the one that wrote it, every time an update lands, so a field that
    /// could not round-trip would present as "this daemon published nothing".
    #[test]
    fn an_identity_survives_being_published_and_read_back() {
        let dir = tempfile::tempdir().expect("a temp dir");
        // SAFETY: single-threaded test, and nothing else reads the variable concurrently.
        unsafe { std::env::set_var("DUCK_RUNTIME_DIR", dir.path()) };

        publish_identity("btd", build_info!()).expect("publishing");
        let read = read_identity("btd").expect("reading it back");

        assert_eq!(read.service, "btd");
        assert_eq!(read.version, env!("CARGO_PKG_VERSION"));
        assert_eq!(read.pid, std::process::id());
        // The exe is this test binary, which is not in a release directory — so there is no release,
        // and that is the honest answer rather than an invented one.
        assert!(read.exe.is_some(), "{read:?}");
        assert_eq!(read.release(), None);

        // A service that published nothing reads as nothing, which is how an old daemon reports.
        assert_eq!(read_identity("padd"), None);

        unsafe { std::env::remove_var("DUCK_RUNTIME_DIR") };
    }

    /// `every_call` is a hand-written list, so a new variant is silently untested unless
    /// someone remembers to add it. Pin the count: adding a `Call` without extending the
    /// list fails here, which is the only thing standing between a new method and it never
    /// being round-tripped at all.
    /// `destination` answers for every call but the one the transport answers itself.
    ///
    /// The `None` arm is a single deliberate case — `system.authenticate`, whose check belongs to
    /// the transport rather than to any service. A second `None` appearing here would mean a call
    /// no service owns, which is a call nobody can serve.
    #[test]
    fn only_authenticate_has_no_service() {
        for call in every_call() {
            let has = call.destination().is_some();
            let expected = !matches!(call, Call::SystemAuthenticate(_));
            assert_eq!(
                has,
                expected,
                "{} destination() = {:?}",
                call.method(),
                call.destination()
            );
        }
    }

    /// A stream holds its connection forever, so it must never share a lane with a call that
    /// expects an answer.
    ///
    /// Pinned because the failure is silent and specific: `update.subscribe` owns its connection
    /// and never reads another request, so anything queued behind it is written into a socket
    /// nobody reads — it never runs, never replies and never errors.
    #[test]
    fn subscriptions_are_the_only_thing_on_the_stream_lane() {
        for call in every_call() {
            if let Some((_, Lane::Stream)) = call.destination() {
                assert!(
                    matches!(
                        call,
                        Call::Subscribe
                            | Call::RobotSubscribe(_)
                            | Call::PadInput
                            | Call::TofStream
                            | Call::HeadImuStream
                            | Call::MapStream
                    ),
                    "{} is on the Stream lane but is not a subscription",
                    call.method()
                );
            }
        }
    }

    /// What a client of `nfc.read` parses: each record a type and a value, a blank tag no
    /// `records` member at all.
    #[test]
    fn a_read_tag_is_records_of_a_type_and_a_value() {
        let read = NfcReadResult {
            read: true,
            uid: Some("04:a1".into()),
            records: vec![
                NfcRecord::Text("walk_mode".into()),
                NfcRecord::Uri("https://pollen.ai".into()),
            ],
            reason: None,
        };
        assert_eq!(
            serde_json::to_value(&read).unwrap(),
            serde_json::json!({
                "read": true,
                "uid": "04:a1",
                "records": [
                    {"type": "text", "value": "walk_mode"},
                    {"type": "uri", "value": "https://pollen.ai"},
                ],
            })
        );
        let blank: NfcReadResult =
            serde_json::from_value(serde_json::json!({"read": true, "reason": "blank"})).unwrap();
        assert!(blank.records.is_empty());
    }

    /// The byte the Pro Controller on duck-d556 answered with, and the others it can send.
    #[test]
    fn a_switch_battery_byte_is_a_level_and_a_charging_bit() {
        let read = PadBattery::from_switch_byte;
        assert_eq!(
            read(0x80),
            PadBattery {
                level: PadBatteryLevel::Full,
                charging: false
            }
        );
        assert_eq!(
            read(0x91),
            PadBattery {
                level: PadBatteryLevel::Full,
                charging: true
            }
        );
        assert_eq!(read(0x6e).level, PadBatteryLevel::Medium);
        assert_eq!(read(0x40).level, PadBatteryLevel::Low);
        assert_eq!(read(0x20).level, PadBatteryLevel::Critical);
        assert_eq!(read(0x0e).level, PadBatteryLevel::Empty);
        assert!(read(0x40).level.is_low() && !read(0x60).level.is_low());
    }

    #[test]
    fn a_pad_without_a_battery_says_nothing_about_one() {
        let pad = Pad {
            mac: "98:B6:E9:5E:BB:DB".into(),
            name: "Pro Controller".into(),
            paired: true,
            trusted: true,
            connected: true,
            battery: None,
        };
        let wire = serde_json::to_value(&pad).unwrap();
        assert!(wire.get("battery").is_none());
        // And a v64 robot's answer reads as no battery.
        let old: Pad = serde_json::from_value(serde_json::json!({
            "mac": "98:B6:E9:5E:BB:DB", "name": "Pro Controller",
            "paired": true, "trusted": true, "connected": true
        }))
        .unwrap();
        assert_eq!(old, pad);
    }

    #[test]
    fn a_battery_reading_is_taken_while_fresh_and_for_its_own_pad() {
        let dir = std::env::temp_dir().join(format!("pad-battery-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let file = dir.join("pad-battery.json");
        std::fs::write(
            &file,
            r#"{"mac":"98:b6:e9:5e:bb:db","level":"low","charging":false,"read_s":1000}"#,
        )
        .unwrap();

        assert!(pad_battery::read_fresh(&file, 1000 + pad_battery::STALE_S).is_some());
        assert!(pad_battery::read_fresh(&file, 1001 + pad_battery::STALE_S).is_none());
        assert!(
            pad_battery::read_fresh(&file, 10).is_some(),
            "a clock stepped back"
        );
        assert!(pad_battery::read_fresh(&dir.join("absent.json"), 1000).is_none());

        let reading = pad_battery::read_fresh(&file, 1000).unwrap();
        let pad = |mac: &str, connected| Pad {
            mac: mac.into(),
            name: String::new(),
            paired: true,
            trusted: true,
            connected,
            battery: None,
        };
        let mut pads = vec![
            pad("78:86:2E:BB:13:28", true),
            pad("98:B6:E9:5E:BB:DB", true),
        ];
        pad_battery::attach(&mut pads, Some(&reading));
        assert_eq!(pads[0].battery, None);
        assert_eq!(pads[1].battery.unwrap().level, PadBatteryLevel::Low);

        // The pad it is about, switched off: a reading from before is not shown on it.
        let mut off = vec![pad("98:B6:E9:5E:BB:DB", false)];
        pad_battery::attach(&mut off, Some(&reading));
        assert_eq!(off[0].battery, None);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn every_call_covers_every_variant() {
        assert_eq!(
            every_call().len(),
            104,
            "a Call variant was added or removed — update every_call() and this count"
        );
    }

    /// Every method name in the list is distinct.
    ///
    /// Worth stating what the count above can and cannot do, because it gave false comfort once.
    /// It catches a list edited without the count being bumped — and it cannot catch a variant
    /// added to [`Call`] and to neither, which is how `pad.input` came to be missing from
    /// `every_call` while this test passed at 44.
    ///
    /// What actually caught that is a property test in a consumer: `mediad`'s route table asserts
    /// that some permitted call reaches every service, and `pad.input` is the only one that
    /// reaches `padd`. So the real defence is tests that *use* the list for something, and this
    /// pair only guards against the cheaper mistake.
    #[test]
    fn every_call_has_a_distinct_method() {
        let calls = every_call();
        let names: std::collections::BTreeSet<_> = calls.iter().map(|c| c.method()).collect();
        assert_eq!(
            names.len(),
            calls.len(),
            "every_call lists the same method twice, so a variant is standing in for another"
        );
    }

    /// `pad.pair` with nothing in it is the *normal* call — "pair whatever pad is in pairing
    /// mode" — and its fields are `skip_serializing_if`, so it is different bytes on the wire from
    /// the populated form `every_call` covers. Both shapes have to survive.
    #[test]
    fn pairing_a_pad_needs_no_parameters() {
        let call = Call::PadPair(PadPairParams::default());
        let params = call.params();
        assert_eq!(params, Value::Object(serde_json::Map::new()), "{params}");
        assert_eq!(Call::parse(call.method(), Some(&params)).unwrap(), call);
        // And an omitted `params` entirely, which is what a hand-written client sends.
        assert_eq!(Call::parse(call.method(), None).unwrap(), call);
    }

    /// Every call must survive the wire unchanged.
    ///
    /// This is what makes `method`, `params` and `parse` one contract: a method wired to
    /// the wrong parameter type in any one of them fails here rather than on a robot.
    #[test]
    fn every_call_round_trips_over_the_wire() {
        for call in every_call() {
            let line = serde_json::to_string(&Request::call(Id::Number(1), &call)).unwrap();
            let request: Request = serde_json::from_str(&line).unwrap();

            assert_eq!(request.method, call.method(), "{line}");
            assert_eq!(request.as_call().unwrap(), call, "{line}");
        }
    }

    #[test]
    fn a_call_serialises_as_jsonrpc() {
        let call = Call::Apply(ApplyParams {
            component: ComponentId::new("daemon"),
            target: Target::Exact(semver::Version::new(1, 4, 2)),
            options: ApplyOptions {
                dry_run: true,
                interrupt_sessions: false,
                from_dir: None,
            },
        });
        let line = serde_json::to_string(&Request::call(Id::Number(1), &call)).unwrap();

        assert!(line.contains(r#""jsonrpc":"2.0""#), "{line}");
        assert!(line.contains(r#""method":"update.apply""#), "{line}");
        assert!(line.contains(r#""dry_run":true"#), "{line}");
        assert!(
            !line.contains("from_dir"),
            "an apply that names no directory must not mention one: {line}"
        );
    }

    /// `from_dir` survives the wire, and only appears when it was asked for.
    ///
    /// The absence half is the load-bearing one. Every other client of this type — `btd`
    /// relaying the app, the periodic scheduler — leaves it `None`, and an apply that
    /// carried `"from_dir":null` would be a sideload request as far as a reader of the
    /// journal or a future daemon is concerned.
    #[test]
    fn from_dir_round_trips_and_is_omitted_when_unset() {
        let call = Call::Apply(ApplyParams {
            component: ComponentId::new("daemon"),
            target: Target::Latest,
            options: ApplyOptions {
                from_dir: Some("/var/tmp/duck-sideload".to_owned()),
                ..Default::default()
            },
        });

        let line = serde_json::to_string(&Request::call(Id::Number(1), &call)).unwrap();
        assert!(
            line.contains(r#""from_dir":"/var/tmp/duck-sideload""#),
            "{line}"
        );

        let back: Request = serde_json::from_str(&line).unwrap();
        assert_eq!(back.as_call().unwrap(), call);
    }

    /// **`robot.do`'s twist is on the wire only when somebody gave one.** A pad, a tag and every
    /// client that predates the field send `{"skill": ...}` and nothing else, which is also what
    /// an older `robotd` — `deny_unknown_fields`, and no `command` — still accepts from a newer
    /// client that names no twist.
    #[test]
    fn a_skill_command_round_trips_and_is_omitted_when_unset() {
        let aimed = Call::RobotDo(DoParams {
            skill: "object-grasp".into(),
            command: Some([0.11, -0.02, 0.0]),
        });
        let line = serde_json::to_string(&Request::call(Id::Number(1), &aimed)).unwrap();
        assert!(line.contains(r#""command":[0.11,-0.02,0.0]"#), "{line}");
        let back: Request = serde_json::from_str(&line).unwrap();
        assert_eq!(back.as_call().unwrap(), aimed);

        let plain = Call::RobotDo(DoParams {
            skill: "object-grasp".into(),
            command: None,
        });
        assert_eq!(
            plain.params(),
            serde_json::json!({ "skill": "object-grasp" }),
            "absent, not null: an older robotd refuses a member it does not know"
        );
        // What an older client sends is what it always meant.
        let old = Call::parse(
            method::ROBOT_DO,
            Some(&serde_json::json!({ "skill": "object-grasp" })),
        )
        .unwrap();
        assert_eq!(old, plain);

        // Three numbers, or it is not a twist.
        for bad in [
            serde_json::json!([0.1, 0.0]),
            serde_json::json!([0.1, 0.0, 0.0, 0.0]),
            serde_json::json!([0.1, null, 0.0]),
            serde_json::json!("0.1,0,0"),
        ] {
            let error = Call::parse(
                method::ROBOT_DO,
                Some(&serde_json::json!({ "skill": "object-grasp", "command": bad })),
            )
            .expect_err("a malformed twist was accepted");
            assert_eq!(error.code, code::INVALID_PARAMS);
        }
    }

    /// An unknown method and unparseable parameters are different failures, and a client
    /// acts on them differently.
    #[test]
    fn unknown_methods_and_bad_params_get_different_codes() {
        let unknown = Request {
            jsonrpc: JSONRPC_VERSION.to_owned(),
            id: Some(Id::Number(1)),
            method: "update.doSomethingElse".to_owned(),
            params: None,
        };
        assert_eq!(unknown.as_call().unwrap_err().code, code::METHOD_NOT_FOUND);

        let malformed = Request {
            jsonrpc: JSONRPC_VERSION.to_owned(),
            id: Some(Id::Number(1)),
            method: method::APPLY.to_owned(),
            params: Some(serde_json::json!({ "wrong": "shape" })),
        };
        assert_eq!(malformed.as_call().unwrap_err().code, code::INVALID_PARAMS);
    }

    /// A `params` member this release does not know is refused, and named, for every method that
    /// takes parameters.
    ///
    /// Pinned across all of them rather than left to fourteen `deny_unknown_fields` attributes being
    /// remembered, because this is where the strictness the `hello` handshake used to supply now
    /// lives — see [`API_VERSION`]. A params type added without the attribute fails here.
    ///
    /// Methods taking *no* parameters are exempt by design: `parse` ignores whatever arrived for
    /// them, so that `{}`, `null` and an absent member all mean the same call.
    #[test]
    fn an_unknown_params_member_is_refused_by_name() {
        for call in every_call() {
            let Value::Object(mut params) = call.params() else {
                panic!(
                    "{} serialised its params as something other than an object",
                    call.method()
                );
            };
            if params.is_empty() {
                continue;
            }
            params.insert("from_a_later_release".to_owned(), Value::Bool(true));

            let error = Call::parse(call.method(), Some(&Value::Object(params)))
                .expect_err(&format!("{} accepted an unknown member", call.method()));
            assert_eq!(error.code, code::INVALID_PARAMS, "{}", call.method());
            assert!(
                error.message.contains("from_a_later_release"),
                "{}: {}",
                call.method(),
                error.message
            );
        }
    }

    /// A no-parameter method must accept whatever a client sent for `params` — `{}`, `null`
    /// or nothing at all. Refusing one of those would be a protocol trap with no upside.
    #[test]
    fn methods_without_params_accept_any_params_field() {
        for params in [
            None,
            Some(Value::Null),
            Some(serde_json::json!({})),
            Some(serde_json::json!({ "ignored": 1 })),
        ] {
            let request = Request {
                jsonrpc: JSONRPC_VERSION.to_owned(),
                id: Some(Id::Number(1)),
                method: method::ROBOT_HEALTH.to_owned(),
                params: params.clone(),
            };
            assert_eq!(
                request.as_call().unwrap(),
                Call::RobotHealth,
                "params: {params:?}"
            );
        }
    }

    /// Only the calls that replace software are authorised. A read-only call caught here
    /// would lock support out of a robot it is meant to be able to inspect.
    #[test]
    fn only_software_changing_calls_are_mutating() {
        let mutating: Vec<&'static str> = every_call()
            .iter()
            .filter(|call| call.is_mutating())
            .map(Call::method)
            .collect();

        assert_eq!(
            mutating,
            vec![
                method::APPLY,
                method::ROLLBACK,
                method::RESET_TO_GOLDEN,
                method::SELECT,
                method::PIN,
                // Powering the machine off is as consequential as rebooting it.
                method::ROBOT_SHUTDOWN,
                // Replacing the policy set is at least as consequential as bonding a pad: it
                // decides what drives fifteen servos. `policy.check` must stay off this list —
                // asking whether a newer gait exists is inspection, and support has to be able
                // to ask it on a robot it may not change.
                method::POLICY_INSTALL,
                // Putting a stranger's network in a slot is at least as consequential as
                // replacing the official set. `policy.check` and `policy.search` stay off this
                // list: asking what exists is inspection, and support has to be able to ask it
                // on a robot it may not change.
                method::POLICY_FETCH,
                // Replacing the detector writes fourteen megabytes to the eMMC and restarts
                // `mediad`. `detector.check` stays off this list, like `policy.check`.
                method::DETECTOR_INSTALL,
                // Binding the robot to an account, and unbinding it. On this list for a reason
                // none of the others share: it decides who can reach the robot from outside the
                // building, and it survives every reboot. `account.status` must stay off it —
                // which account a robot thinks it belongs to is the first thing support asks.
                method::ACCOUNT_LOGIN,
                method::ACCOUNT_LOGOUT,
                // Replacing the operating system and booting the other slot both end in a reboot
                // into a different root filesystem. `os.status` and `os.check` must stay off this
                // list, like `update.check`.
                method::OS_APPLY,
                method::OS_SWITCH,
                // Whether the OS updates itself from now on, `update.pin`'s kind of decision.
                method::OS_SET,
                method::NET_CONNECT,
                method::NET_FORGET,
                method::SYSTEM_SET_NAME,
                method::SYSTEM_SET_LOOKS,
                method::SYSTEM_REBOOT,
                method::SYSTEM_SET_PAIRING_PIN,
                // Bonding a pad decides what may drive this robot. `pad.status` must stay off this
                // list: reading which pads are paired is exactly the kind of inspection support
                // needs on a robot it is not allowed to reconfigure.
                method::PAD_PAIR,
                method::PAD_FORGET,
                // Forgetting the map is not recoverable. `map.status` and `map.grid` must stay off
                // this list: where a robot thinks it is is the first question about a lost one.
                method::MAP_WIPE,
            ]
        );
    }

    /// Every call naming a component must expose it: `updaterd` logs it alongside the
    /// caller's uid, and a missing one makes the audit line useless.
    #[test]
    fn component_carrying_calls_expose_it() {
        for call in every_call() {
            let carries_one = matches!(
                call.method(),
                method::CHECK
                    | method::APPLY
                    | method::ROLLBACK
                    | method::RESET_TO_GOLDEN
                    | method::SELECT
                    | method::PIN
                    | method::LIST_INSTALLED
            );
            assert_eq!(call.component().is_some(), carries_one, "{}", call.method());
        }
    }

    #[test]
    fn notifications_carry_no_id() {
        let note = Request::notify_progress(&Progress {
            component: ComponentId::new("daemon"),
            phase: Phase::Downloading,
            percent: Some(42),
            detail: None,
        });

        let line = serde_json::to_string(&note).unwrap();
        assert!(!line.contains("\"id\""), "{line}");
        assert!(note.is_notification());
    }

    /// The id is genuinely absent on a notification, not null, and it must still parse when
    /// the server sends one to a subscriber that reconnected.
    #[test]
    fn a_notification_parses_without_an_id_field() {
        let line = r#"{"jsonrpc":"2.0","method":"update.progress","params":{"component":"model","phase":"health_gate","percent":null,"detail":null}}"#;
        let request: Request = serde_json::from_str(line).unwrap();

        assert!(request.is_notification());
        assert_eq!(request.as_progress().unwrap().phase, Phase::HealthGate);
    }

    /// A response carries a result or an error, never both.
    #[test]
    fn responses_omit_the_half_they_do_not_use() {
        let ok = Response::ok(
            Some(Id::Number(7)),
            &CheckResult::UpToDate {
                installed: semver::Version::new(1, 0, 0),
            },
        );
        let line = serde_json::to_string(&ok).unwrap();
        assert!(!line.contains("\"error\""), "{line}");
        let back: Response = serde_json::from_str(&line).unwrap();
        assert!(matches!(
            back.result_as::<CheckResult>().unwrap(),
            CheckResult::UpToDate { .. }
        ));

        let failed = Response::err(
            Some(Id::Number(7)),
            Error::new(code::BUSY, "another update is in progress"),
        );
        let line = serde_json::to_string(&failed).unwrap();
        assert!(!line.contains("\"result\""), "{line}");
        assert!(line.contains("\"code\":1"), "{line}");
    }

    /// An omitted `reason` must stay omitted: `updaterd` distinguishes "unhealthy with a
    /// reason" from "unhealthy".
    #[test]
    fn robot_results_round_trip() {
        let healthy = HealthResult {
            healthy: true,
            ..Default::default()
        };
        let line = serde_json::to_string(&healthy).unwrap();
        assert!(!line.contains("reason"), "{line}");
        assert_eq!(
            serde_json::from_str::<HealthResult>(&line).unwrap(),
            healthy
        );

        let sick = HealthResult {
            reason: Some("motors not responding".into()),
            ..Default::default()
        };
        let line = serde_json::to_string(&sick).unwrap();
        assert_eq!(serde_json::from_str::<HealthResult>(&line).unwrap(), sick);
    }

    /// The three shapes a pad subscriber has to tell apart travel under one tag, and a frame
    /// keeps every field a cadence is measured from. A `Frame` that deserialised as `Attached`
    /// would present a dropped link as a fresh device.
    #[test]
    fn pad_reports_round_trip_under_their_tag() {
        let attached = PadReport::Attached {
            device: Box::new(PadInputDevice {
                name: "Xbox Wireless Controller".into(),
                node: "/dev/input/event5".into(),
                unique: Some("78:86:2e:bb:13:28".into()),
                bus: PadInputDevice::BUS_BLUETOOTH,
                vendor: 0x045e,
                product: 0x0b13,
                axes: vec![PadAxis {
                    code: 0,
                    name: "ABS_X".into(),
                    min: -32768,
                    max: 32767,
                    flat: 128,
                    fuzz: 16,
                    value: -3,
                }],
                buttons: vec![PadKey {
                    code: 0x130,
                    name: "BTN_SOUTH".into(),
                    pressed: false,
                }],
            }),
        };
        let frame = PadReport::Frame(PadFrame {
            seq: 412,
            at_us: 1_755_500_000_123_456,
            since_us: Some(7_920),
            events: vec![
                PadEvent {
                    kind: 3,
                    code: 0,
                    value: -1583,
                    name: "ABS_X".into(),
                },
                PadEvent {
                    kind: 0,
                    code: 0,
                    value: 0,
                    name: "SYN_REPORT".into(),
                },
            ],
            after_drop: false,
            socket_dropped: 0,
        });
        let detached = PadReport::Detached {
            why: "read failed: No such device (os error 19)".into(),
        };

        for report in [attached, frame, detached] {
            let line = serde_json::to_string(&Request::notify_pad_report(&report)).unwrap();
            assert!(line.contains(r#""method":"pad.report""#), "{line}");
            let back: Request = serde_json::from_str(&line).unwrap();
            assert!(back.is_notification(), "a report answers nothing");
            assert_eq!(back.as_pad_report().unwrap(), report, "{line}");
        }
    }

    /// The two counters that only ever mean bad news stay off a healthy frame, which is most of
    /// them at 125 reports a second — and a reader must still see `false` and `0` rather than a
    /// missing field it has to interpret.
    #[test]
    fn a_clean_frame_carries_neither_alarm() {
        let clean = PadFrame {
            seq: 1,
            at_us: 10,
            since_us: None,
            events: vec![],
            after_drop: false,
            socket_dropped: 0,
        };
        let line = serde_json::to_string(&clean).unwrap();
        assert!(!line.contains("after_drop"), "{line}");
        assert!(!line.contains("socket_dropped"), "{line}");
        assert!(!line.contains("since_us"), "{line}");
        assert_eq!(serde_json::from_str::<PadFrame>(&line).unwrap(), clean);

        let troubled = PadFrame {
            after_drop: true,
            socket_dropped: 3,
            since_us: Some(640_000),
            ..clean
        };
        let line = serde_json::to_string(&troubled).unwrap();
        assert!(line.contains(r#""after_drop":true"#), "{line}");
        assert!(line.contains(r#""socket_dropped":3"#), "{line}");
        assert_eq!(serde_json::from_str::<PadFrame>(&line).unwrap(), troubled);
    }

    /// A pad on a cable is not a link with nothing wrong with it — it is a link that is not
    /// there. `pad-link-test.sh` refuses to measure one, and the live view has to say the same.
    #[test]
    fn a_usb_pad_is_not_on_the_radio() {
        let usb = PadInputDevice {
            name: "Xbox Wireless Controller".into(),
            node: "/dev/input/event5".into(),
            unique: None,
            bus: PadInputDevice::BUS_USB,
            vendor: 0,
            product: 0,
            axes: vec![],
            buttons: vec![],
        };
        assert!(!usb.over_bluetooth());
        assert!(
            PadInputDevice {
                bus: PadInputDevice::BUS_BLUETOOTH,
                ..usb
            }
            .over_bluetooth()
        );
    }

    /// The beacon's round trip, which the broadcasting half and the scanning half both depend on.
    #[test]
    fn a_beacon_survives_the_advertisement() {
        let beacon = ChoraleBeacon {
            piece: 3,
            beat: 217,
            register: 56,
            id: 0x9F,
            conductor: 0x02,
            round: 201,
            timed: true,
            roster: vec![(56, 0x9F), (140, 0x02), (200, 0x71)],
            piece_check: 0,
        };
        let bytes = beacon.to_bytes();
        assert_eq!(ChoraleBeacon::from_bytes(&bytes), Some(beacon.clone()));
        assert!(beacon.singing());
        // A full quartet singing a *downloaded* piece — the longest beacon, 24 bytes with the
        // piece check — stays a legacy advertisement: the payload, plus the AD header (length,
        // type, company id) and room for BlueZ's flags field, inside 31.
        let quartet = ChoraleBeacon {
            piece: 247,
            piece_check: 0xF3A2,
            roster: vec![(56, 0x9F), (140, 0x02), (200, 0x71), (90, 0xFFFF)],
            ..beacon.clone()
        };
        let quartet_bytes = quartet.to_bytes();
        assert_eq!(quartet_bytes.len(), 24);
        assert_eq!(ChoraleBeacon::from_bytes(&quartet_bytes), Some(quartet));
        assert!(
            quartet_bytes.len() + 4 + 3 <= 31,
            "{} bytes: {quartet_bytes:?}",
            quartet_bytes.len()
        );
        // The flag is not the count: an untimed relay round-trips as untimed.
        let untimed = ChoraleBeacon {
            timed: false,
            ..beacon.clone()
        };
        assert_eq!(
            ChoraleBeacon::from_bytes(&untimed.to_bytes()),
            Some(untimed)
        );

        // Idle: willing, but nothing under way, and nobody seated. What a duck waiting for company
        // advertises.
        let idle = ChoraleBeacon {
            piece: ChoraleBeacon::IDLE,
            roster: Vec::new(),
            ..beacon.clone()
        };
        assert!(!idle.singing());
        assert_eq!(
            ChoraleBeacon::from_bytes(&idle.to_bytes()),
            Some(idle),
            "an idle beacon still round-trips"
        );

        // A duck finds its own seat in the roster, which is how it learns its part.
        assert_eq!(beacon.seat_of(56, 0x9F), Some(0));
        assert_eq!(beacon.seat_of(200, 0x71), Some(2));
        assert_eq!(
            beacon.seat_of(56, 0x00),
            None,
            "same register, different duck"
        );
        // And the registers come back as pitch centres for the seating fold.
        let registers = beacon.roster_registers();
        assert_eq!(registers.len(), 3);
        assert!(registers[0] < registers[1] && registers[1] < registers[2]);
    }

    /// The roster's length is part of the layout, so a truncated or overlong payload is not a
    /// beacon — a lenient read would seat a quartet from three ducks' worth of bytes.
    #[test]
    fn a_roster_of_the_wrong_length_is_not_a_beacon() {
        let good = ChoraleBeacon {
            piece: 1,
            beat: 0,
            register: 56,
            id: 1,
            conductor: 1,
            round: 0,
            timed: true,
            roster: vec![(56, 1), (140, 2)],
            piece_check: 0,
        };
        let bytes = good.to_bytes();
        assert!(ChoraleBeacon::from_bytes(&bytes).is_some());
        // One byte short, one byte long, and a count that disagrees with what follows.
        assert_eq!(ChoraleBeacon::from_bytes(&bytes[..bytes.len() - 1]), None);
        let mut long = bytes.clone();
        long.push(0);
        assert_eq!(ChoraleBeacon::from_bytes(&long), None);
        let mut lying = bytes.clone();
        // The count byte sits after tag, piece, beat, register, the two id bytes, the two
        // conductor bytes and the round.
        lying[9] = 4;
        assert_eq!(ChoraleBeacon::from_bytes(&lying), None);
        // More ducks than there are parts is not a chorale.
        let crowd = ChoraleBeacon {
            roster: vec![(1, 1), (2, 2), (3, 3), (4, 4), (5, 5), (6, 6)],
            ..good
        };
        let bytes = crowd.to_bytes();
        let back = ChoraleBeacon::from_bytes(&bytes).expect("truncated to four, not refused");
        assert_eq!(back.roster.len(), ChoraleBeacon::MAX_ROSTER);
    }

    /// The piece check rides only with a downloaded piece, after the roster: a built-in piece's
    /// beacon is the layout before v76 to the byte, and a downloaded one without its check (or a built-in
    /// one with a stray pair of bytes) is not a beacon.
    #[test]
    fn only_a_downloaded_piece_carries_its_check() {
        let built_in = ChoraleBeacon {
            piece: 2,
            beat: 9,
            register: 56,
            id: 7,
            conductor: 7,
            round: 1,
            timed: true,
            roster: vec![(56, 7), (140, 8)],
            piece_check: 0,
        };
        let plain = built_in.to_bytes();
        assert_eq!(plain.len(), 10 + 2 * 3, "no check on a built-in piece");
        assert_eq!(ChoraleBeacon::from_bytes(&plain), Some(built_in.clone()));
        let mut stray = plain.clone();
        stray.extend([0xF3, 0xA2]);
        assert_eq!(ChoraleBeacon::from_bytes(&stray), None);

        let downloaded = ChoraleBeacon {
            piece: 175,
            piece_check: 0x2F50,
            ..built_in
        };
        let bytes = downloaded.to_bytes();
        assert_eq!(
            &bytes[bytes.len() - 2..],
            &[0x2F, 0x50],
            "the check, big-endian, last"
        );
        assert_eq!(ChoraleBeacon::from_bytes(&bytes), Some(downloaded));
        assert_eq!(
            ChoraleBeacon::from_bytes(&bytes[..bytes.len() - 2]),
            None,
            "a downloaded piece without its check"
        );
    }

    /// The tag is what stops a scanner reading the *other* advertising instance's IPv4 address as a
    /// beat. Four bytes of address are a plausible beacon without it.
    #[test]
    fn an_address_payload_is_not_mistaken_for_a_beacon() {
        // 192.168.1.42, as `btd::adv` would broadcast it.
        assert_eq!(ChoraleBeacon::from_bytes(&[192, 168, 1, 42]), None);
        // Nor is anything else of the wrong length, or the right length with the wrong tag.
        for length in [0usize, 1, 4, 6, 16] {
            assert_eq!(
                ChoraleBeacon::from_bytes(&vec![ChoraleBeacon::TAG; length]),
                None,
                "{length} bytes"
            );
        }
        assert_eq!(ChoraleBeacon::from_bytes(&[0x00, 1, 2, 3, 4, 0]), None);
        // The first layout — tag `0xC0`, no conductor or round — is not this beacon. A duck on an
        // older release is somebody else's advertisement, not a performance to join.
        assert_eq!(
            ChoraleBeacon::from_bytes(&[0xC0, 1, 5, 56, 0x12, 0x34, 1, 56, 0x12, 0x34]),
            None
        );
    }

    /// The register byte has to be fine enough to cast from and wide enough for every duck, or two
    /// robots would seat the ensemble differently and sing each other's parts.
    #[test]
    fn a_quantised_register_is_good_enough_to_cast_from() {
        let round_trip = |hz: f64| {
            ChoraleBeacon {
                piece: 1,
                beat: 0,
                register: ChoraleBeacon::quantise_register(hz),
                id: 0,
                conductor: 0,
                round: 0,
                timed: false,
                roster: Vec::new(),
                piece_check: 0,
            }
            .pitch_center_hz()
        };
        for hz in [110.0, 160.0, 214.4, 389.2, 491.5, 519.0, 620.0] {
            let back = round_trip(hz);
            assert!(
                (back - hz).abs() <= ChoraleBeacon::REGISTER_STEP_HZ / 2.0 + 1e-9,
                "{hz} Hz came back as {back}"
            );
        }
        // Ordering survives, which is the only property casting actually asks of it.
        assert!(ChoraleBeacon::quantise_register(214.4) < ChoraleBeacon::quantise_register(389.2));
        // And the whole population fits without sitting on either clamp — a duck at the floor
        // would be indistinguishable from every other duck at the floor.
        assert!(ChoraleBeacon::quantise_register(110.0) > 0);
        assert!(ChoraleBeacon::quantise_register(620.0) < 255);
        assert_eq!(
            ChoraleBeacon::quantise_register(50.0),
            0,
            "clamps, not wraps"
        );
        assert_eq!(ChoraleBeacon::quantise_register(10_000.0), 255);
    }

    /// The theremin block is absent while the instrument is down, and named when it is up:
    /// a v12 client must see byte-for-byte the frame it saw before, and a v13 one must find
    /// the field where the docs say it is.
    #[test]
    fn the_laser_block_is_absent_until_tracking_is_on() {
        let mut state = a_state();
        let off = serde_json::to_string(&state).unwrap();
        assert!(!off.contains("laser"), "{off}");

        state.laser = Some(LaserTrackState {
            camera: "looking at 1–15 Hz".into(),
            dot: Some(LaserDot {
                seen: true,
                ray: Some([0.1, 0.3]),
                px: Some([400.0, 900.0]),
                pixels: 12,
                peak_yuv: Some([210, 110, 190]),
                ..Default::default()
            }),
            target_m: Some([0.8, -0.1]),
            walk: true,
            ..Default::default()
        });
        let on = serde_json::to_string(&state).unwrap();
        let back: RobotState = serde_json::from_str(&on).unwrap();
        assert_eq!(back.laser, state.laser);
        // Tracking that is not driving the head says nothing about it, rather than `false`.
        let block = serde_json::to_value(&state.laser).unwrap();
        assert!(block.get("head").is_none(), "{block}");
    }

    /// Soccer mode is absent from `robot.mode` and `robot.state` while it is off, so an older
    /// client reads the frames it always did, and `{"active": true}` is manual soccer.
    /// A v70 client's `detector.*` — no params at all, or only a version — still decodes, and
    /// means the duck: naming a detector is the only new thing on the wire.
    #[test]
    fn detector_calls_without_a_name_are_the_duck() {
        let check: Request =
            serde_json::from_str(r#"{"jsonrpc":"2.0","id":1,"method":"detector.check"}"#).unwrap();
        assert_eq!(
            check.as_call().unwrap(),
            Call::DetectorCheck(DetectorSelect::default())
        );
        let install: Request = serde_json::from_str(
            r#"{"jsonrpc":"2.0","id":2,"method":"detector.install","params":{"version":"v3"}}"#,
        )
        .unwrap();
        assert_eq!(
            install.as_call().unwrap(),
            Call::DetectorInstall(DetectorInstallParams {
                version: Some("v3".into()),
                detector: None,
            })
        );
    }

    #[test]
    fn soccer_is_absent_until_switched_on() {
        let off = serde_json::to_string(&ModeResult {
            mode: "walk".into(),
            soccer: None,
            ..Default::default()
        })
        .unwrap();
        assert_eq!(off, r#"{"mode":"walk"}"#);
        let manual: SoccerParams = serde_json::from_str(r#"{"active": true}"#).unwrap();
        assert_eq!(
            manual,
            SoccerParams {
                active: true,
                autonomous: false
            }
        );
        let call = Call::parse(
            method::ROBOT_SOCCER,
            Some(&serde_json::json!({"active": true, "autonomous": true})),
        )
        .unwrap();
        assert_eq!(
            call,
            Call::RobotSoccer(SoccerParams {
                active: true,
                autonomous: true
            })
        );

        let mut state = a_state();
        assert!(!serde_json::to_string(&state).unwrap().contains("soccer"));
        state.soccer = Some(SoccerState {
            autonomous: true,
            phase: "approaching".into(),
            target_m: Some([0.6, 0.1]),
            ..Default::default()
        });
        let back: RobotState =
            serde_json::from_str(&serde_json::to_string(&state).unwrap()).unwrap();
        assert_eq!(back.soccer, state.soccer);
        let empty: BallDetectParams = serde_json::from_str("{}").unwrap();
        assert_eq!(empty, BallDetectParams::default());
        assert!(serde_json::from_str::<BallDetectParams>(r#"{"u_mn": 10}"#).is_err());
    }

    /// `media.laser` with no params is the defaults, and a misspelt threshold is refused rather
    /// than silently ignored — the thresholds are the whole of tuning this.
    #[test]
    fn laser_detect_params_default_and_refuse_unknown_keys() {
        let empty: LaserDetectParams = serde_json::from_str("{}").unwrap();
        assert_eq!(empty, LaserDetectParams::default());
        assert!(serde_json::from_str::<LaserDetectParams>(r#"{"core_mn": 10}"#).is_err());
    }

    #[test]
    fn the_theremin_block_is_absent_until_there_is_a_theremin() {
        let mut state = a_state();
        let down = serde_json::to_string(&state).unwrap();
        assert!(!down.contains("theremin"), "{down}");

        state.theremin = Some(ThereminState {
            hand_range_m: Some(0.31),
            note_hz: Some(412.0),
            mouth: 0.64,
            zones: 9,
            held: false,
            sensor: Some("12 usable · 255:40 4*:12 5*:8 1:4".into()),
        });
        let up = serde_json::to_string(&state).unwrap();
        assert!(up.contains(r#""theremin":{"hand_range_m":0.31"#), "{up}");
        assert!(up.contains(r#""note_hz":412.0"#), "{up}");
        // A silent theremin omits the note rather than sending a zero, which would read as
        // "playing 0 Hz".
        state.theremin = Some(ThereminState::default());
        let silent = serde_json::to_string(&state).unwrap();
        assert!(!silent.contains("note_hz"), "{silent}");
        assert!(!silent.contains("hand_range_m"), "{silent}");

        // And it round-trips: a client reads back what the daemon sent.
        let back: RobotState = serde_json::from_str(&up).unwrap();
        assert_eq!(back.theremin.expect("present").note_hz, Some(412.0));
        let back: RobotState = serde_json::from_str(&down).unwrap();
        assert_eq!(back.theremin, None);
    }

    /// The brain reads petting and noises off the state stream, and a frame from a v37 daemon has
    /// no `hearing` at all. It must parse as "nothing is listening", not fail, or `autod` against
    /// a half-updated robot would drop every frame.
    #[test]
    fn hearing_is_absent_until_something_listens_and_counts_when_it_does() {
        let quiet = serde_json::to_string(&a_state()).unwrap();
        assert!(!quiet.contains("hearing"), "{quiet}");
        assert!(!quiet.contains("source"), "{quiet}");
        let back: RobotState = serde_json::from_str(&quiet).unwrap();
        assert_eq!(back.hearing, None);
        assert_eq!(back.movement.source, None);

        let mut state = a_state();
        state.hearing = Some(HearingState {
            petting: true,
            noises: 3,
            voices: 1,
        });
        let line = serde_json::to_string(&state).unwrap();
        let back: RobotState = serde_json::from_str(&line).unwrap();
        assert_eq!(back.hearing, state.hearing);
    }

    /// A v37 client's hello carries no name, and must keep being served.
    #[test]
    fn a_hello_without_a_name_still_parses() {
        let hello: HelloParams = serde_json::from_str(r#"{"api_version":37}"#).unwrap();
        assert_eq!(hello.client, None);
        let head: HeadParams = serde_json::from_str(r#"{"head_yaw":0.3}"#).unwrap();
        assert_eq!(head.alpha, None, "absent means the shared rate");
    }

    /// `move` and `loop` are Rust keywords, so the fields are renamed on the wire. A typo
    /// in either rename is invisible in Rust and breaks every consumer, so pin the JSON.
    #[test]
    fn robot_state_uses_the_documented_field_names() {
        // Only the fields this test is about; everything else is `a_state()`'s business, so
        // the next field added to `RobotState` does not have to be typed out again here.
        let state = RobotState {
            movement: MoveState {
                requested: [0.4, 0.0, 0.0],
                applied: [0.15, 0.0, 0.0],
                source: Some("padd".into()),
                limited_by: vec!["deadman".into()],
            },
            policy: "walk".into(),
            ..a_state()
        };

        let line = serde_json::to_string(&Request::notify_state(&state)).unwrap();
        assert!(line.contains(r#""method":"robot.state""#), "{line}");
        assert!(line.contains(r#""move":"#), "{line}");
        assert!(line.contains(r#""loop":"#), "{line}");
        assert!(!line.contains("movement"), "{line}");
        assert!(!line.contains("control_loop"), "{line}");

        let back: Request = serde_json::from_str(&line).unwrap();
        assert!(back.is_notification(), "state carries no id");
        assert_eq!(back.as_state().unwrap(), state);
        assert_eq!(Request::parse_state(&line).unwrap(), state);
    }

    /// The fast read gives what the slow one does, and nothing for any other line.
    #[test]
    fn parse_state_reads_what_as_state_reads() {
        let state = RobotState {
            policy: "walk".into(),
            ..a_state()
        };
        let line = serde_json::to_string(&Request::notify_state(&state)).unwrap();
        let slow = serde_json::from_str::<Request>(&line).unwrap().as_state();
        assert_eq!(Request::parse_state(&line), slow);
        assert!(slow.is_some());
        let other = line.replace("\"robot.state\"", "\"robot.other\"");
        assert_eq!(Request::parse_state(&other), None);
        assert_eq!(Request::parse_state("not json"), None);
    }

    /// Velocity and load must reach the wire under the names the docs promise, and must
    /// survive a round trip. They are the only measurements of joint motion and external
    /// force this protocol carries; a rename here is silent in Rust and leaves every
    /// consumer reading nothing.
    #[test]
    fn velocity_and_load_ride_under_their_documented_names() {
        let mut state = a_state();
        // Distinguishable, and distinguishable *from each other* — a swap of the two blocks
        // would otherwise round-trip happily.
        state.velocities = (0..15).map(|i| i as f64 * 0.1).collect();
        state.currents_ma = (0..15).map(|i| 100.0 + i as f64).collect();

        let line = serde_json::to_string(&Request::notify_state(&state)).unwrap();
        assert!(line.contains(r#""velocities":"#), "{line}");
        assert!(line.contains(r#""currents_ma":"#), "{line}");

        let back = serde_json::from_str::<Request>(&line)
            .unwrap()
            .as_state()
            .unwrap()
            .clone();
        // Compared approximately, on this protocol's own rule that exact equality is not a
        // comparison to offer about a measurement (see `SafetyState`, which drops `Eq` for
        // exactly this reason). A JSON round trip is not bit-exact for every f64.
        let close = |a: &[f64], b: &[f64], what: &str| {
            assert_eq!(a.len(), b.len(), "{what}: length");
            for (i, (x, y)) in a.iter().zip(b).enumerate() {
                assert!((x - y).abs() < 1e-9, "{what}[{i}]: {x} vs {y}");
            }
        };
        close(&back.velocities, &state.velocities, "velocities");
        close(&back.currents_ma, &state.currents_ma, "currents_ma");
    }

    /// A `robotd` predating these fields sends a frame without them, and a client must be able
    /// to tell *not reported* from *reported as zero*. A robot at rest and a robot that cannot
    /// tell you what it is doing look nothing alike, and rendering one as the other is how a
    /// dashboard says "no load" about a servo cooking itself.
    ///
    /// The same rule `odom` established, applied to two more blocks.
    #[test]
    fn an_older_frame_reports_no_velocity_rather_than_zero() {
        let line = serde_json::to_string(&Request::notify_state(&a_state())).unwrap();
        assert!(
            !line.contains("velocities") && !line.contains("currents_ma"),
            "empty blocks must not be serialised at all: {line}"
        );

        let back = serde_json::from_str::<Request>(&line)
            .unwrap()
            .as_state()
            .unwrap()
            .clone();
        assert!(back.velocities.is_empty(), "absent is not a vec of zeros");
        assert!(back.currents_ma.is_empty(), "absent is not a vec of zeros");
    }

    /// A minimal frame: everything present, nothing interesting.
    ///
    /// The one place a full [`RobotState`] is spelled out in this module. A test that cares
    /// about two fields overrides those two — `RobotState { policy: "walk".into(), ..a_state() }`
    /// — so an additive field is one line here rather than one line per test.
    fn a_state() -> RobotState {
        RobotState {
            footsteps: None,
            fetch: None,
            camera_view: None,
            t: 1.5,
            movement: MoveState {
                requested: [0.0; 3],
                applied: [0.0; 3],
                source: None,
                limited_by: Vec::new(),
            },
            head: [0.0; 4],
            policy: "stand".into(),
            safety: SafetyState {
                fallen: false,
                limp: false,
                gravity: [0.0, 0.0, -1.0],
                gain: Some(200),
                picked_up: false,
            },
            control_loop: LoopState {
                hz: 49.8,
                missed: 0,
            },
            joints: vec![0.0; 15],
            targets: vec![0.0; 15],
            velocities: Vec::new(),
            currents_ma: Vec::new(),
            impact_guard: Vec::new(),
            odom: OdomState::default(),
            theremin: None,
            laser: None,
            soccer: None,
            follow: None,
            object: None,
            autonomous: false,
            reserved: None,
            chorale: None,
            ducks: Vec::new(),
            t_ns: 0,
            imu: None,
            frames: None,
            skeleton: Vec::new(),
            hearing: None,
        }
    }

    /// An unlimited command must not carry an empty array — a consumer checking
    /// truthiness on `limited_by` should see the field absent, not present-and-empty.
    #[test]
    fn an_unlimited_command_omits_limited_by() {
        let movement = MoveState {
            requested: [0.0; 3],
            applied: [0.0; 3],
            source: None,
            limited_by: Vec::new(),
        };
        let line = serde_json::to_string(&movement).unwrap();
        assert!(!line.contains("limited_by"), "{line}");
    }

    /// `degraded` must default to false, so an older `robotd` that never sends the field
    /// keeps the strict behaviour: unhealthy means roll back.
    #[test]
    fn health_without_the_degraded_field_is_not_degraded() {
        let answer: HealthResult =
            serde_json::from_str(r#"{"healthy":false,"reason":"motors not responding"}"#).unwrap();
        assert!(!answer.degraded);
    }

    /// And it is absent from the wire when false, so the common answers stay small.
    #[test]
    fn degraded_is_omitted_when_false_and_present_when_true() {
        let plain = HealthResult {
            healthy: true,
            ..Default::default()
        };
        assert!(!serde_json::to_string(&plain).unwrap().contains("degraded"));

        let bench = HealthResult {
            degraded: true,
            reason: Some("no answer from the motor bus".into()),
            ..Default::default()
        };
        let line = serde_json::to_string(&bench).unwrap();
        assert!(line.contains(r#""degraded":true"#), "{line}");
        assert_eq!(serde_json::from_str::<HealthResult>(&line).unwrap(), bench);
    }

    /// An `imu` section from a `robotd` that predates a field must still parse.
    ///
    /// The regression this exists for reverted a good release. `consecutive_stale_blocks` was
    /// added below and released; a branch that had merged `main` before that sent the section
    /// without it, and the resident `updaterd` rejected the whole reply — so a robot serving its
    /// socket with the loop at 50 Hz was reported as "not healthy within 30s: unreachable".
    ///
    /// Literal JSON rather than a struct with a field omitted, because a struct cannot express
    /// "this field does not exist", which is the entire failure.
    #[test]
    fn an_imu_section_missing_its_newest_field_still_parses() {
        let answer: HealthResult =
            serde_json::from_str(r#"{"healthy":true,"imu":{"ready":true,"stale_blocks":3}}"#)
                .unwrap();

        let imu = answer
            .imu
            .expect("the section was sent, so it must survive");
        assert_eq!(imu.stale_blocks, 3, "what was sent must be kept");
        assert_eq!(
            imu.consecutive_stale_blocks, 0,
            "and what was not sent reads as nothing to report"
        );
        assert!(
            !imu.frozen(),
            "a default run must never look like a dead IMU"
        );
        assert!(
            !imu.missing,
            "and an older robotd never claims the board is gone"
        );
    }

    /// A `robot.state` frame from a `robotd` predating odometry has no `odom`
    /// key; a monitor built after it must read that as a robot at the origin,
    /// not a parse error. Literal JSON because a struct cannot express "this
    /// field does not exist".
    #[test]
    fn a_state_frame_missing_odom_still_parses() {
        let state: RobotState = serde_json::from_str(
            r#"{
                "t": 1.0,
                "move": {"requested": [0,0,0], "applied": [0,0,0]},
                "head": [0,0,0,0],
                "policy": "held",
                "safety": {"fallen": false, "limp": false},
                "loop": {"hz": 50.0, "missed": 0},
                "joints": [],
                "targets": []
            }"#,
        )
        .expect("an old frame must parse");
        assert_eq!(state.odom, OdomState::default());
        assert_eq!(state.odom.position, [0.0; 3]);
    }

    /// Same for the bus counters, where a missing counter means "no failures" by construction.
    #[test]
    fn a_bus_section_missing_a_counter_still_parses() {
        let answer: HealthResult =
            serde_json::from_str(r#"{"healthy":true,"bus":{"consecutive_errors":2}}"#).unwrap();

        assert_eq!(answer.bus.consecutive_errors, 2);
        assert_eq!(answer.bus.startup_failures, 0);
    }

    /// An absent battery must stay absent, not become zero volts.
    ///
    /// This is the answer for the first second after startup, for a bus that cannot reply,
    /// and for an older `robotd` that has never heard of the field. A `0.0` default would
    /// make every one of those render as a flat pack — alarming, and wrong.
    #[test]
    fn a_missing_battery_is_unknown_not_empty() {
        let answer: HealthResult = serde_json::from_str(r#"{"healthy":true}"#).unwrap();
        assert!(answer.battery.is_none());

        let unread = HealthResult {
            healthy: true,
            ..Default::default()
        };
        assert!(!serde_json::to_string(&unread).unwrap().contains("battery"));

        let measured = HealthResult {
            battery: Some(Battery {
                volts: 7.62,
                percent: 63.75,
            }),
            ..unread
        };
        let line = serde_json::to_string(&measured).unwrap();
        assert!(line.contains(r#""volts":7.62"#), "{line}");
        assert_eq!(
            serde_json::from_str::<HealthResult>(&line).unwrap(),
            measured
        );
    }

    /// A local build must say so, rather than looking like a release whose revision was
    /// simply not logged.
    #[test]
    fn build_info_is_explicit_about_an_unknown_revision() {
        let local = BuildInfo {
            version: "0.2.0",
            revision: None,
            built_at: None,
        };
        assert_eq!(local.to_string(), "0.2.0 (rev unknown, not a CI build)");

        let released = BuildInfo {
            version: "0.2.0",
            revision: Some("abc1234"),
            built_at: Some("2026-07-28T12:00:00Z"),
        };
        assert_eq!(
            released.to_string(),
            "0.2.0 (rev abc1234, built 2026-07-28T12:00:00Z)"
        );
    }

    #[test]
    fn build_info_macro_reports_the_calling_crate() {
        assert_eq!(build_info!().version, env!("CARGO_PKG_VERSION"));
    }

    /// A wifi passphrase must never reach a log, and this is the only params struct where that
    /// is true — so the redaction is hand-written and therefore able to rot. `{:?}` is what
    /// every `tracing` call site uses, so that is what is checked.
    #[test]
    fn a_wifi_key_is_redacted_from_debug_output() {
        let secret = "correct horse battery staple";
        let params = NetConnectParams {
            ssid: "Home".into(),
            psk: Some(secret.into()),
        };

        let debug = format!("{params:?}");
        assert!(
            !debug.contains(secret),
            "the key reached Debug output: {debug}"
        );
        assert!(debug.contains("Home"), "{debug}");
        // Presence still visible: "wrong password" and "no password sent" are different bugs.
        assert!(debug.contains("redacted"), "{debug}");

        let open = NetConnectParams {
            ssid: "Cafe".into(),
            psk: None,
        };
        assert!(format!("{open:?}").contains("none"), "{open:?}");
    }

    /// The PIN must be redacted for the same reason a wifi key is: it is the only thing standing
    /// between a paired peer and the robot.
    #[test]
    fn a_pairing_pin_is_redacted_from_debug_output() {
        let params = AuthenticateParams {
            pin: "482913".into(),
        };
        let debug = format!("{params:?}");
        assert!(
            !debug.contains("482913"),
            "the PIN reached Debug output: {debug}"
        );
        assert!(debug.contains("redacted"), "{debug}");
        // And still reaches the wire, or nothing could check it.
        assert!(serde_json::to_string(&params).unwrap().contains("482913"));
    }

    /// Redaction must not extend to the wire, or `configd` would receive no key at all.
    #[test]
    fn a_wifi_key_still_serialises() {
        let params = NetConnectParams {
            ssid: "Home".into(),
            psk: Some("s3cret".into()),
        };
        let line = serde_json::to_string(&params).unwrap();
        assert!(line.contains("s3cret"), "{line}");
        assert_eq!(
            serde_json::from_str::<NetConnectParams>(&line).unwrap(),
            params
        );

        // An open network omits the field rather than sending null, so a backend can tell
        // "no key" from "empty key".
        let open = NetConnectParams {
            ssid: "Cafe".into(),
            psk: None,
        };
        assert!(!serde_json::to_string(&open).unwrap().contains("psk"));
    }

    /// `Target` must survive the wire in all five forms, and the three that carry data must
    /// not be confusable. `latest` is a bare string while the others are single-key objects,
    /// which is what an externally-tagged enum with `rename_all = "snake_case"` produces —
    /// pinned here because this JSON is a contract with `btd` and the app, not an
    /// implementation detail free to change when someone adjusts a derive.
    #[test]
    fn target_round_trips_in_every_form() {
        let cases = [
            (Target::Latest, r#""latest""#),
            (
                Target::Exact(semver::Version::new(1, 2, 3)),
                r#"{"exact":"1.2.3"}"#,
            ),
            (Target::Ref("my-branch".into()), r#"{"ref":"my-branch"}"#),
            (Target::Staging, r#""staging""#),
            (
                Target::StagingExact(semver::Version::new(0, 3, 0)),
                r#"{"staging_exact":"0.3.0"}"#,
            ),
        ];
        for (target, expected) in cases {
            let line = serde_json::to_string(&target).unwrap();
            assert_eq!(line, expected, "{target:?}");
            assert_eq!(serde_json::from_str::<Target>(&line).unwrap(), target);
        }
    }

    /// A transcript line is one flat object, because it is read with `cat` at least as often
    /// as with `robotctl`.
    #[test]
    fn a_run_record_is_one_flat_line() {
        let record = RunRecord {
            at: 1_700_000_000,
            event: RunEvent::Phase {
                phase: Phase::Downloading,
                detail: Some("184.2 MB".into()),
            },
        };
        let line = serde_json::to_string(&record).unwrap();
        assert_eq!(
            line,
            r#"{"at":1700000000,"event":"phase","phase":"downloading","detail":"184.2 MB"}"#
        );
        assert_eq!(serde_json::from_str::<RunRecord>(&line).unwrap(), record);
    }

    /// One line from a later release must not cost the reader the rest of the run.
    ///
    /// The pairing is not hypothetical: during a daemon update the `robotctl` on the board and
    /// the `updaterd` that wrote the file can come from different releases, and that window is
    /// exactly when someone is reading a transcript.
    #[test]
    fn an_unknown_run_event_keeps_the_rest_of_the_transcript() {
        let from_the_future = r#"{"at":1700000001,"event":"quantum_realignment","spin":7}"#;
        let record: RunRecord = serde_json::from_str(from_the_future).unwrap();
        assert_eq!(record.at, 1_700_000_001);
        assert_eq!(record.event, RunEvent::Unrecognised);
    }

    /// An `update.log` entry written before transcripts existed still parses, and still means
    /// what it meant.
    #[test]
    fn a_log_entry_without_a_run_still_parses() {
        let old = r#"{"at":1,"component":"daemon","from":"0.1.3","to":"0.1.4","outcome":{"kind":"success"}}"#;
        let entry: LogEntry = serde_json::from_str(old).unwrap();
        assert_eq!(entry.run, None);
        // And it round-trips back to the same line: an absent run must not become `"run":null`
        // in a file an older `updaterd` may still read.
        assert_eq!(serde_json::to_string(&entry).unwrap(), old);
    }

    /// A branch name with slashes is a valid git ref and must survive verbatim. `feature/foo`
    /// is the common case, and anything clever here would mangle it silently.
    #[test]
    fn a_ref_with_a_slash_survives_the_wire() {
        let target = Target::Ref("feature/nested/name".into());
        let line = serde_json::to_string(&target).unwrap();
        assert_eq!(serde_json::from_str::<Target>(&line).unwrap(), target);
    }

    /// A local build reports no revision, and that must reach the wire as `null` rather
    /// than an absent field — one shape whatever the value.
    #[test]
    fn hello_result_round_trips_with_and_without_a_revision() {
        let local = HelloResult {
            api_version: API_VERSION,
            daemon_version: Some(semver::Version::new(0, 1, 0)),
            revision: None,
        };
        let line = serde_json::to_string(&local).unwrap();
        assert!(line.contains("\"revision\":null"), "{line}");
        assert_eq!(serde_json::from_str::<HelloResult>(&line).unwrap(), local);

        let released = HelloResult {
            revision: Some("abc1234".into()),
            ..local
        };
        let line = serde_json::to_string(&released).unwrap();
        assert_eq!(
            serde_json::from_str::<HelloResult>(&line).unwrap(),
            released
        );
    }

    /// Both clients print a hit through this, so the contract is here rather than in either of
    /// them: quoted description, bare URL, and nothing at all for what the publisher did not say.
    #[test]
    fn a_hit_renders_only_what_the_publisher_wrote() {
        let bare = PolicySearchHit {
            id: "someone/microduck-thing".into(),
            origin: "community".into(),
            ..Default::default()
        };
        assert!(bare.details().is_empty());

        let described = PolicySearchHit {
            description: Some("Bows from a stand.".into()),
            ..bare.clone()
        };
        assert_eq!(described.details(), vec!["  \"Bows from a stand.\""]);

        let both = PolicySearchHit {
            preview: Some("https://huggingface.co/a/b/resolve/main/media/preview.mp4".into()),
            ..described
        };
        assert_eq!(
            both.details(),
            vec![
                "  \"Bows from a stand.\"",
                "  https://huggingface.co/a/b/resolve/main/media/preview.mp4",
            ]
        );

        // A clip and no sentence is an ordinary repo, not a shape to special-case.
        let silent = PolicySearchHit {
            preview: Some("https://huggingface.co/a/b/resolve/main/preview.mp4".into()),
            ..bare
        };
        assert_eq!(
            silent.details(),
            vec!["  https://huggingface.co/a/b/resolve/main/preview.mp4"]
        );
    }
}

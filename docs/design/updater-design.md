# Robot Daemon Update System — Design

Status: draft · Date: 2026-07-22 · Owner: pierre

## 1. Context

The robot runs a Rust daemon on a Raspberry-Pi-class board (Raspberry Pi OS /
Debian). The daemon handles motor control, kinematics, a small ML gait model,
and streams video/audio over HTTP/WebRTC. A Bluetooth (BLE) service exposes
configuration and provisioning. Robots ship to non-developer clients; updates
must be triggerable from a companion mobile app with a few taps.

We need a way to update the shipped software safely in the field.

Sequencing and milestones live in [`roadmap.md`](../project/roadmap.md).

The surrounding system — service split, IPC, state ownership, the robot API and
remote/WebRTC access — is covered in [`architecture.md`](architecture.md). This
document is the update system only.

## 2. Goals / Non-goals

**Goals**
- Update the **daemon binary** and the **ML gait model + config** *independently*
  (they will effectively never ship together).
- Support **several models** (walk, jump, stand, …) that version and update
  **independently** and are all loaded at once, each gated by daemon compatibility
  (§5.5).
- Trigger + monitor updates from the mobile app.
- **Force-upgrade off known-bad releases** via a minimum-version floor.
- Never brick a robot: atomic apply, signed artifacts. Automatic rollback exists but is off by
  default (§8).
- Keep it simple; no fleet backend.
- Be **reusable across the team's other robots** with minimal adaptation.
- Support a per-component **post-install hook** for migrations / one-off steps.

**Non-goals (for now)**
- OTA of the OS / kernel / drivers (handled out-of-band, see §11).
- Fleet management: staged rollouts, per-device telemetry, dashboards.
  Model is "latest version, all robots."
- Delta/diff updates. Full artifacts are small enough at our cadence.

## 3. Key decisions & rationale

| Decision | Choice | Why |
|---|---|---|
| Update granularity | Application-level (not A/B image) | Only daemon + model change; OS is static. A/B (RAUC/Mender) would be over-engineering. Since revisited for the Yocto image, which has A/B slots and its own updater — §11. |
| Transport | Robot **pulls** from CDN over its own wifi | Robot has internet; phone is trigger + progress only. Big payloads never touch BLE. |
| Hosting | **GitHub Releases** (daemon) + **HF Hub** (model) | Zero backend; each is a natural home for its artifact. Engine treats "source" as pluggable. |
| Signing | **minisign** (CI signs, robot verifies) | Battle-tested format, tiny verify crate, simple key management. |
| Channels | One per independently-versioned thing: `daemon`, plus one per model | Different cadences; models reload without a full restart. |
| Rollback | Versioned dirs + atomic symlink swap + health gate | Simple, robust, no partitioning needed. |
| Reuse | Config-driven generic engine | Same engine everywhere; each robot declares its components. |

Cadence expectation *for client-facing releases*: a daemon release every ~2–3
weeks for the first months, then every ~2–3 months. The model updates on its own
separate rhythm.

But **internal** iteration runs far hotter (the prototype saw ~8 tags in 3 days),
so the system must serve two rhythms: a fast internal `staging` stream and a slow,
curated `stable` stream (§16.3). That's what makes the staging channel and
scripted rollback load-bearing rather than optional polish.

### 3.1 Prerequisite: the robot needs its own internet access

The transport decision above has a setup consequence worth stating outright:
**an update requires the robot to have working internet on its own network
interface.** Wifi provisioning is therefore a prerequisite of updating, not an
independent feature — the bootstrap order is *pair over BLE → provision wifi →
update* — and a robot that has never been provisioned cannot be updated at all.

The phone's own connectivity is not a substitute. Realistic sustained BLE
application throughput is on the order of 10–30 kB/s once connection intervals
and iOS's pacing are accounted for, which puts a daemon artifact in the tens of
minutes and a model bundle in the hours. That is why payloads never traverse BLE
(§13): the limit is the link, not the protocol, so no amount of framing work
recovers it.

What still works with no network at all: `rollback` and `reset-to-golden` (§8.2)
operate purely on releases already on disk. They need no manifest and no source,
and move no bytes, so they fit inside BLE trivially and `btd` serves them even
with `robotd` dead (§4.1). **An unprovisioned or offline robot is therefore
recoverable, just not upgradeable** — the right side of that trade to fail on.

Delivering an artifact over the phone instead is possible as a fallback, but it
is not the normal path and still needs a real link (wifi or USB, never BLE).
See §17.

## 4. Architecture

`systemd` is the supervisor (lifecycle, restart-on-crash, ordering, watchdog).

```
systemd
├── robotd     motor control · kinematics · gait ML · sensor loop   [RT-ish core]
├── mediad     video/audio capture · WebRTC/HTTP                     [isolated: media crash ≠ dead motors]
├── btd        BLE GATT server (bluer): wifi provisioning, naming, update trigger/progress
└── updaterd   the update engine (this document)
                    ↕ local IPC (unix socket) with robotd + btd
```

**Structural rule:** the updater is a *separate unit* from what it updates. A
process cannot cleanly replace its own running binary, and the updater must
survive a daemon crash to perform rollback.

**Corollary — `updaterd` must be resident, and must exclude itself from the
restart set.** `updaterd` and `btd` both ship *inside* the daemon artifact, so a
naive "restart everything" would kill the executor mid-swap or mid-health-gate.
`on_apply` therefore restarts everything the release ships **except** those two.

**Excluded from the in-flight restart is not the same as skipped**, and reading it that way was the
bug. Deferring them to "the next boot or an explicit later restart" left both running the old binary
indefinitely: a resident `updaterd` rejected a newer `robotctl` with "client speaks API v4, daemon
speaks v3" (that refusal is gone — the stale binary was the fault, not the disagreement), and `btd`
fixes were tested against binaries that had never been running. So
`RESTART_AFTER_REPLYING` schedules each through a systemd transient timer 5 s after the outcome is on
the wire — long enough for a single write, short enough that nobody is waiting. The reason for each
exclusion expires at exactly that moment: the update is finished, and the reply `btd` was carrying
has been delivered.

Nothing here waits for a reboot, and `robotctl health`'s unit block is where to confirm it: it prints
the release each process is *running from*, which is the only place a deferred restart that failed
would show up.

The set is derived from the release's own `systemd/*.service` files rather than read from the
board's config, and the two exclusions live in code (`NEVER_RESTART`) rather than in configuration:
they are properties of what those daemons *are*, not choices an operator should be able to get
wrong. The earlier design put the list in `/etc/robot/updater.toml`, which `install.sh` preserves —
so a board provisioned before a daemon existed never restarted it, and the update said success
anyway (`install-path-gap.md` §4).

**What this does not cover, and the shape of the answer.** Not restarting `updaterd` protects the
*in-flight* update. It says nothing about whether the new `updaterd` works, and it defers finding out
to the next boot — by which time the update is committed, nobody is watching, and recovery lives in
`Engine::recover_on_start`, i.e. **inside the process that is failing to start**. `Restart=on-failure`
then crash-loops a few times and gives up, leaving a robot with no update daemon and no way to update
out of it. That contradicts the promise that recovery works when the robot is already broken.

Two layers close it, and they catch different things. **The first is implemented**; the second is
its own PR.

1. **Self-test the new binary before committing**, and restart `updaterd` after the reply is sent.
   A read-only mode — config loaded, engine constructed, exiting *before* recovery — catches a wrong
   architecture, a missing library, an immediate panic, and the likely one: a new `updaterd` that
   rejects the board's existing `updater.toml`, which is the operator's file and preserved across
   installs. Failing there rolls back cheaply, with no reboot. The restart must be **detached**,
   because the engine runs inside the `update.apply` RPC and would otherwise hand the client a broken
   pipe instead of its outcome. The same "restart after replying" reasoning extends to `btd`.

   Note what the *existing* `--check-only` is not: it runs `recover_on_start` for real before honouring
   the flag, so it increments every armed trial's boot count and can revert an update. It is an
   operator tool, not a probe, and using it mid-update would have a second engine mutating the store
   the first one is working on.

   As built: `self_test_updaterd` runs after the shipped units restart and before the health gate,
   only where `on_apply` is a restart — a model component has no `updaterd`, and the bootstrap
   install forces `on_apply=none` precisely because nothing is installed yet. `Error::SelfTest`
   carries the binary's last line of stderr, so "config error: unknown field `foo`" reaches the
   rollback reason rather than being flattened into "unreachable".

   The restarts go through `systemd-run --on-active=5s`, and two details there are load-bearing. A
   *child process* would sit in `updaterd`'s cgroup and be killed partway through restarting its own
   parent; a transient unit is not. And the update lock is dropped **before** anything is spawned,
   because a fork duplicates every open descriptor in the process — including locks held by other
   engines in the same process, which surfaced as unrelated operations failing with `Busy` in the
   test suite.

2. **A boot-time net outside `updaterd`**, for what slips through: a check that watches each
   boot for whether the release brought its daemons up, and a `/bin/sh` rescue in the installed base
   swaps `current` to golden if it did not. It has to live outside this process and outside the
   release, because the failure it exists for is an `updaterd` that does not start — at which point
   `recover_on_start` and the boot counter below are both unreachable. It cannot fix hardware: a
   `robotd` that fails for want of servo power fails identically on golden, the same distinction the
   health gate draws between unhealthy and degraded. [`boot-recovery-net.md`](boot-recovery-net.md)
   owns it.

This is also why the update logic cannot live in `btd`: as a client of the
update, `btd` cannot be the thing performing it — it would kill itself partway
through. `btd` stays a thin transport, and the resident `updaterd` owns the state
machine, the single-flight lock, boot recovery, and any periodic/mandatory check
(§8.1) where no client is present at all.

`btd` is a thin relay: it forwards "check" / "apply" to `updaterd` and streams
progress back to the phone. It never moves the payload itself.

### 4.1 Invariant: `btd` and `updaterd` survive a dead `robotd`

**`btd` and `updaterd` must start, run, and remain fully usable even if `robotd`
is crashed, crash-looping, or absent.** They are the recovery path — if they can
only work when the robot is healthy, then the one situation where a client
actually needs them is the situation where they don't work. This is the single
most important structural property for not bricking a robot in the field.

Concretely:
- **No systemd dependency on `robotd`.** No `Requires=`/`After=robotd`, no shared
  fate. `btd` and `updaterd` come up on boot independently and stay up.
- **No hard IPC dependency.** Every call into `robotd` (the "safe to restart?"
  check, health probes, model reload) is *optional and timeout-bounded*. A dead
  socket is a normal, expected answer — never a hang, never a panic, never a
  refusal to serve the phone.
- **Degraded-mode semantics.** With `robotd` down, the safe-to-restart check
  trivially passes (nothing is moving) and `updaterd` proceeds. Health gating
  falls back to "does the new `robotd` come up and report healthy" — which is
  exactly the check that matters when recovering from a bad release.
- **`btd` reports the truth.** The app must be able to see "daemon unhealthy,
  version X, last update failed" and offer *update* / *rollback* / *reset to
  golden* (§8.2) from that state. A robot that can't walk must still be able to
  explain itself and accept a fix.
- **Minimal dependency surface.** These two are the last line of defence, so keep
  them boring: few dependencies, no ML runtime, no media stack, no GPU/camera
  access. A bug in the interesting code must not be able to take down the
  recovery path.
- **Separately updatable, conservatively.** `btd`/`updaterd` ship in the daemon
  artifact, so a bad release could in principle break them too — which is what
  the golden release (§8.2) and boot-counter revert (§8) exist to catch. Treat
  changes to these two as higher-risk than changes to `robotd`.

Corollary for `updaterd`: it should never *require* `btd` either. A local
`robotctl` (§15) over the unix socket must be able to drive recovery even if BLE
itself is broken.

## 5. Update model

### 5.1 Channels

Two logical channels, each with its own manifest and version line:

- `daemon` — the `robotd` / `mediad` / `btd` binaries + supporting files.
- `model`  — gait model weights + behavior/config bundle.

The two channels live on **different hosts**, which the engine handles via a
pluggable `source` per component:
- `daemon` → **GitHub Releases**, tag `daemon-v1.4.2`, assets = artifact +
  `.minisig` + manifest.
- `model` → **HF Hub** repo, versioned by git revision/tag; files resolved at
  `https://huggingface.co/ORG/MODEL/resolve/<rev>/<file>`. "Latest" = a moving
  tag/branch or the newest tag. We still `minisign` the model artifact ourselves
  and store the `.minisig` alongside — HF does not sign for us.

### 5.2 Artifact

One compressed tarball per release, e.g. `daemon-1.4.2.tar.zst`, containing:

```
bin/robotd  bin/mediad  bin/btd        # (daemon channel)
model/gait.onnx  config/…              # (model channel)
version.toml                           # semver, min_hw_rev, schema_version
hooks/postinstall                      # optional, executable, versioned+signed
```

### 5.3 Manifest

A small JSON published as a release asset (and referenced by a stable URL, see
§6). Signed with minisign.

```json
{
  "channel": "daemon",
  "version": "1.4.2",
  "url": "https://github.com/ORG/REPO/releases/download/daemon-v1.4.2/daemon-1.4.2.tar.zst",
  "sha256": "…",
  "sig_url": "https://github.com/ORG/REPO/releases/download/daemon-v1.4.2/daemon-1.4.2.tar.zst.minisig",
  "min_hw_rev": 3,
  "schema_version": 2,
  "min_supported": "1.5.1",
  "changelog": "…"
}
```

`schema_version` is **migration context, not a compatibility gate**. Gating on it
would be self-defeating: the engine judging a manifest is always the *previous*
release's engine, so refusing `schema_version > supported` would make every schema
bump undeliverable — including the release carrying the engine that understands it.
The post-install hook performs the migration; the engine passes the numbers through
(§9).

`min_supported` is the **minimum-version floor** (§8.1). Included in the schema
from v1 even if unused at first — it cannot be retrofitted onto robots that
never learned to look for it.

There is deliberately **no** `not_valid_after` field yet: manifest expiry is the
defence against freeze attacks, and the decision to take on its operational cost
is deferred in §8.4.2. Adding it later is additive (absent = no expiry), unlike
`min_supported`, so it does not need reserving now. `model` manifests additionally carry
`model_api` (§5.5).

### 5.4 Signing / trust

- CI signs both the **artifact** and the **manifest** with the private minisign
  key (kept in CI secrets, offline master ideally).
- The robot ships with a **set of trusted minisign public keys**
  (`/etc/robot/trusted_keys/`), not a single key. A signature is valid if it
  verifies against *any* trusted key. This is the trust anchor — no PKI needed.
- **Key rotation:** shipping a *set* from day one means a lost/compromised key
  is survivable — publish an update signed by an existing key that adds the new
  key and (later) retires the old one. A single baked-in key would make a lost
  key an unrecoverable dead update path.
- Optionally reserve a distinct **dev key** in the set, gated behind a flag, for
  the team's local sideload path (§15).
- Verification order on the robot: verify manifest signature → download artifact
  → verify sha256 → verify artifact signature. **No unsigned bytes are ever
  executed or extracted to a live path.**

#### Key custody

Generate keys with `cargo xtask keygen`, which refuses to write into the repository and
writes secret keys `0600`.

| key | encrypted | private half lives | in trusted set of |
|---|---|---|---|
| `release-1.pub/.key` | yes | password manager **and** CI secrets | every robot |
| `release-2.pub/.key` | yes, **different passphrase** | password manager only — **never CI** | every robot |
| `release-3.pub/.key` | yes, **different passphrase** | offline; ideally never on a networked machine | every robot |
| `team.dev.pub/.key` | no | team store + CI | built into every `updaterd`, usable on dev boards only |

Three things this table encodes, each easy to get wrong:

1. **The spare must ship from the first image.** A robot verifies against the key set
   baked into it, so a replacement cannot be introduced over the air later — a lost sole
   key means re-flashing every robot by hand.
2. **The spare must differ in passphrase *and* exposure.** Its purpose is surviving a
   compromise of the first; `release.key` is in CI by necessity, so `release-2.key` must
   not be. Sharing a passphrase collapses both into one.
3. **Passphrases are generated, not chosen.** They are never typed — they live in a
   password manager and a secret store — so memorability buys nothing, while minisign's
   scrypt parameters (32 MiB, opslimit 2²⁰) are only a modest brake on an offline attack
   against a leaked key file. ≥128 bits, e.g. `openssl rand -base64 24`.

Releases are signed **in CI**, not locally — a deliberate choice, with the approval gate
that compensates for it documented in [`ci-setup.md`](../project/ci-setup.md).

The dev key is deliberately unencrypted: CI signs non-interactively, and a passphrase
stored beside the key it protects adds little. Its real protection is structural: it counts
only on a robot that has been made a dev board.

#### Dev boards

Every `updaterd` carries the dev public key built in (`deploy/dev-key/team.dev.pub`, compiled
into `updater::verify::BUILTIN_DEV_KEY`), always marked dev-only. A dev-only key is usable only
when dev keys are allowed, and they are allowed when either of these holds:

- the file `allow-dev-builds` (`duck_ipc_proto::DEV_BUILDS_MARKER`) exists in `state_dir` —
  written by `sudo robotctl configure --allow-dev-daemon on`, removed by `off`, and toggled by
  the `allow_dev_daemon` row of the `robotctl configure` editor; or
- `allow_dev_keys = true` in `updater.toml` — what boards provisioned by `install.sh` with
  `DUCK_DEV_KEY` carry, alongside a `team.dev.pub` copied into `trusted_keys_dir`.

The marker is the supported way. It lives in `state_dir`, under `/var/lib/robot`, because on an
A/B robot `/etc` belongs to the image and an OS update replaces it: a flag in `updater.toml` or a
key file in `/etc/robot/trusted_keys` would quietly stop being there after the next OS update.
And built in, rather than a file, because the file had to be copied by hand under exactly the
right name — a copy not ending `.dev.pub` would have been trusted as a *release* key.

So there is one barrier, not two: a root-only switch on the robot. That is what it is worth
anyway — root on a robot can already install anything. Both are read at `updaterd` startup;
the command restarts it. The shipped `updater.toml` keeps `allow_dev_keys = false`, and nothing
ships the marker.

### 5.5 Models: one component each

There are several models — walk, jump, stand, ground-pick — **each versioned
independently**, and all loaded at once rather than one selected from many.

**The control policies went the other way, and this section is the general rule rather than
what they do.** They are produced as a family by one training run and the slot→file mapping
depends on the drive mode, so they ship as a single `policies` component and a per-slot override
covers the rest — see [`policy-channel-design.md`](policy-channel-design.md) §9. What stays true
here is the shape: a component is a thing with its own version line, and a robot may have as many
as it has such things.

That is exactly what a *component* is: a thing with its own version line. So each
model is its own entry in `updater.toml`, and no special store layout is needed:

```toml
[component.model-walk]
install_dir = "/opt/robot/model/walk"
source      = { type = "hf_hub", repo = "ORG/gait-walk", revision = "main" }
on_apply    = { action = "reload", unit = "robotd", signal = "SIGHUP" }

[component.model-jump]
install_dir = "/opt/robot/model/jump"
source      = { type = "hf_hub", repo = "ORG/gait-jump", revision = "main" }
on_apply    = { action = "reload", unit = "robotd", signal = "SIGHUP" }
```

Each then gets, for free and independently: its own rollback target, golden release,
pin, boot-counter trial, and known-bad history. `robotctl update apply model-walk`
updates one model without touching the others. Trying an older version of one is
`robotctl update select model-walk 1.1.0` — `select` repoints at any installed
release without downloading.

Models use `reload` (SIGHUP → re-`mmap` weights) rather than `restart`, so a weights
swap never drops motor control. Per-component `on_apply` is what makes that natural,
and a core reason models and the daemon stay separate components.

**A "library layout" was tried and removed.** An earlier draft had a `Layout::Library`
mode (`library/<ver>/` + an `active` symlink) meant to hold several named bundles with
one selected. It could not actually do that — it varied only two directory names, so
it was identical in capability to the normal layout while *looking* like a feature.
Worse, "many installed, one active" is not the shape the models have: they are all
active simultaneously. Deleted.

If a *single* slot ever needs competing alternatives (two different walk models, user
picks one), that is a genuine `(name, version)` store key and a real change — see §17.
Nothing in the current design pretends to support it.

**Compatibility (kept light).** The daemon advertises a **model API version**
(`model_api`, e.g. `1`) describing the sensor-input / actuator-output contract it
implements. Each model manifest declares the `model_api` it requires. Rule: a model
loads only if `model.model_api <= daemon.model_api`.

The API version bumps when the interface changes — e.g. a model starts consuming a
**new sensor input** or emitting a **new output**. This means:
- A model needing API `2` is refused on a daemon that only speaks `1` → the app
  prompts to update the daemon first.
- Old models keep working on newer daemons (backward compatible), so nothing breaks on
  a daemon upgrade.

History: `1` feed-forward 61 → 14; `2` adds recurrent (LSTM) state; `3` the mouth family,
65 → 15 (the mouth a policy joint, its command the last observation).

An unreachable `robotd` makes this *unknown* rather than incompatible, which is a
reason to wait for a model but not for the daemon — see §5.4's `Compatibility` note.

### 5.6 Hardware: one build, declared boards

**Current target: Radxa Zero 3** (RK3566, Cortex-A55 → `aarch64`) running **Armbian
26.2.x** with the **Debian 13 (Trixie)** userland, Rockchip BSP kernel 6.1.115.
Provisional — the closest board to hand rather than a final choice — but it is what the
build and test tooling aims at.

Build and verification: `scripts/board-test.sh` cross-compiles with `cargo-zigbuild`
(`zig cc` supplies the cross sysroot and the C compiler `zstd` needs) and runs the
binaries on real ARM64 Linux in containers.

The glibc floor is pinned at **2.31** (yielding an actual floor of 2.30) rather than
Trixie's 2.41, and the script runs the binaries on **Trixie only** — the userland we ship.
Armbian offers others for this board; testing configurations nobody runs costs job time to
defend a claim we do not need, and `BOARD_IMAGES=` overrides it for a one-off check.

The pin is not about those alternatives. It defends against the *build host*: unpinned, the
build links against whatever glibc the developer's machine or the CI runner has, which is
newer than the board's — it links cleanly and then fails to load on the robot, with nothing
in the build output pointing at the cause. 2.31 is simply well below the target, which
costs nothing.

The kernel version is not a constraint: `flock`, `SO_PEERCRED` and `statvfs` all long
predate 6.1.

What the container cannot cover, and hardware must: a real `systemctl restart`
(`on_apply` has never run against systemd), eMMC write behaviour and timing, `statvfs`
against the real filesystem, and whether the health-gate timeouts suit a robot that
takes tens of seconds to stand up.

**Every board, one build.** The Zero 3W and the beta (with either face board) are all RK3566, so one aarch64 release
runs on either. No variant / IMU / camera matrix, no per-device hardware profile, no artifact
selection logic: what differs between the boards is the daemon's business, keyed on the board
the robot declares, not the updater's.

What the updater keeps is deliberately minimal:
- **`min_hw_rev`** in the manifest (§5.3): one integer, refused when it is above the robot's.
- **The robot's revision is its declared board**: `[board] version` in `robotd.toml`
  (`robotd_params::board::Board::hw_rev`: zero3 is 1, beta is 2, face-board-v1 is 3), read before every check.
  `hw_rev` in `updater.toml` applies only when no board is declared — every robot installed
  before the board was a setting carries `hw_rev = 1`, and a board provisioned against a
  release that still shipped it does too, so it cannot be allowed to outrank the board.
- A **stable device ID** for the update log (§8.3) and any future phone-home. The
  SoC serial works and survives reflashes — no provisioning step needed to obtain
  it. Where it is read differs per board ([`app-path-design.md`](app-path-design.md) §8.2).

#### Retiring a board

A board is retired by giving it a last release, in `Board::last_release`. That one change
does both halves:

- **The warning.** From the release that sets it, `robotctl health` on that board says updates
  end at that version. Set it a few releases ahead, so the warning is on robots for a while.
- **The cut-off.** `xtask package` derives `min_hw_rev` from the table
  (`board::min_hw_rev`): the lowest revision among the boards the release being packaged still
  supports. The first release after a board's last is packaged above that board's revision, and
  the updater already on the board refuses it — `requires hardware revision 2 or newer`. That
  check has been in every updater since the first, so retiring a board needs nothing from the
  robots being retired.

`min_hw_rev` is one number, so boards retire oldest first; a test holds the table to that.
A prerelease sorts below its release, so a dev build of a board's last release still installs
on it.

### 5.7 Robot-specific state must survive updates

The requirement that *does* carry over: some files belong to **this** robot, and
an update or rollback must never destroy them. Three classes, treated
differently:

| Class | Examples | Lifecycle |
|---|---|---|
| **Shipped** (replaced) | binaries, policy bundles, default config, static systemd units | Under `releases/<ver>/`; swapped atomically |
| **Robot-specific** (never touched) | calibration data, per-device generated assets, learned/persisted state (maps, personality, habits) | Outside release dirs; **preserved across update *and* rollback** |
| **User preferences** (preserved, migrated) | robot name, wifi credentials, active model selection, app-set tunables | Own config file; migrated by hooks (§9) on `schema_version` bumps |

Two rules:
1. Release dirs are **disposable**. Anything that must survive lives in
   `/var/lib/robot/` ([`architecture.md`](architecture.md#the-shape-of-it) has
   the rule, and why not `/etc/robot/`). A rollback must not lose user data or force the
   client to recalibrate.
2. **Runtime config lives in a config file, not in the systemd unit.** Units are
   shipped and static; they read a config file the updater never overwrites.
   (The prototype bakes CLI flags into a generated unit at install time, so
   reinstalling silently resets settings — a trap worth naming.)

Corollary: regenerating per-device assets must be keyed off a stable seed and
done only when genuinely needed, never unconditionally on every update.

## 6. Hosting on GitHub Releases

- Artifact + `.minisig` + `manifest.json` are assets on each release.
- "What's the latest?" resolves via one of:
  - **Stable redirect URL** `…/releases/latest/download/<asset>` — but GitHub's
    "latest" is repo-wide, so this only works cleanly with **one channel per repo**.
  - **GitHub API** query for the newest tag matching a channel prefix
    (`daemon-v*`) — works with a single shared repo. Preferred if we keep both
    channels in one repo.

  **Decided: the API, by tags.** `updaterd` reads `git/matching-refs/tags/<prefix>` — the
  channel's tags only, filtered by GitHub — and takes the highest semver whose release exists,
  is not a draft, and is not flagged prerelease (staging allows the flag). A tag with no release,
  which is every release while it builds, falls through to the one below; five in a row is
  reported. It does **not** list releases: that listing carries every dev build with all of its
  assets, ~35 KB each, so its size follows the repository's activity rather than the channel's.
  At 67 releases its first page passed the 1 MiB metadata cap and every robot stopped updating
  (#421). Robots on 0.17.4 and older still read it, 100 per page, and 0.17.5 reads it 20 per
  page; either breaks again when a page outgrows the cap, and only deleting releases unblocks
  them. A dev ref never used either list: `--ref <branch>` asks
  for `releases/tags/daemon-dev-<branch>` directly.
- CI side: `cargo-dist` can build and publish signed artifacts to GitHub
  Releases; we host manifests as additional assets.

### 6.1 A private repository cannot serve the fleet — so this one does not stay private

**Decided (2026-08-26): publish `pollen-robotics/microduck`.** While it is private a robot in
the field cannot download anything, and the reason is worth keeping because it is not obvious:
a private repo's `releases/download/<tag>/<asset>` URL returns **404 with or without a token**.
Verified directly:

| URL | private repo |
|---|---|
| `https://github.com/<repo>/releases/download/<tag>/<asset>` | 404, authenticated or not |
| `https://api.github.com/repos/<repo>/releases/assets/<id>` + `Accept: application/octet-stream` | 200 with a token |

So the engine resolves every asset through the API endpoint, which works for a **developer's
board** — `GITHUB_TOKEN` is in the environment and `--ref` installs a branch build — and for a
public repo, but not for a customer robot, which has no token and should not have one: a
fleet-wide credential baked into an image leaks and cannot be rotated without reflashing, the
same problem the signing keys are tiered to avoid.

Three other options were on the table, and are recorded because the decision could be revisited
if the source ever needs to close again:

| option | keeps zero-backend | notes |
|---|---|---|
| A **public repo holding only release artifacts** | yes | signatures are what make an artifact safe, not obscurity — an artifact repo leaks build metadata and nothing else. Source stays private. The fallback if this repo ever goes private again. |
| An object store or CDN with a plain HTTP source | mostly | one more thing to own and pay for; the source trait already abstracts it. |
| A read-only token in the image | yes | rejected: an unrotatable fleet credential. |

**Going public changes no code.** The API path stays correct — it is the one path for private
and public alike, which is why it was written that way.

**What it does change is a budget.** Unauthenticated GitHub API requests are limited to 60 per
hour *per IP*, and a token lifts that; a robot in someone's home has no token, so its checks
spend from the anonymous pool shared by everything behind that address. At `check_interval =
"6h"` and a handful of calls per check, one duck is nowhere near it — a room of twenty on the
same wifi, updating together, can be. It is not a correctness problem: `http.rs` already reads
403 and 429 as "come back later" and says so in the message. It is a reason to prefer
`browser_download_url` for the bytes once the repo is public, since object downloads from
`objects.githubusercontent.com` spend nothing from that pool, and to keep the API path for
private repos and dev boards. Worth doing before a room full of ducks exists, not before the
first one ships.

## 7. `updaterd` state machine

```
receive trigger (from btd)  ── check | apply(version)
        │
        ▼
PREFLIGHT (§7.2):  single-flight lock · clock/NTP sane · robot stopped · disk space free
        │  (any fail → report + exit, no changes)
        ▼
fetch manifest ──► verify manifest signature ──► compare version, check min_hw_rev / model_api / pin / downgrade
        │                                                    │ (nothing to do / incompatible)
        ▼                                                    └─► report + exit
download artifact ──► verify sha256 ──► verify artifact signature
        │
        ▼
extract to releases/<ver>.tmp/  ──► orphaned-unit check (§7.3) ──► [pre_install hook]
        │                                    │ (an installed unit execs a binary this release lacks)
        │                                    └─► report + exit, nothing swapped
        ▼
atomic symlink swap:  current → releases/<ver>        (rename(2), same fs)
        │
        ▼
[post_install hook]  ──► apply: restart (daemon) | reload+SIGHUP (model)
        │
        ▼
HEALTH GATE (poll robotd over unix socket, timeout per component)
        │
   ┌────┴─────────────────────────┐
 healthy                        not healthy / hook failed / timeout
   │                                │
 prune old (keep_previous)      ROLLBACK: swap symlink back, re-apply, mark failed
   │                                │
 report success                 report failure
```

Any non-zero hook exit, failed health probe, or timeout is treated identically:
**abort and roll back.**

### 7.1 On-disk layout

```
/opt/robot/daemon/
├── releases/1.4.1/     ← previous (kept for rollback)
├── releases/1.4.2/     ← new
├── current → releases/1.4.2     ← systemd units point at current/
└── golden  → releases/1.4.1     ← never pruned; what the rescue reads
```

Atomicity is a single `rename(2)` of the symlink on the same filesystem. No
half-written state is ever live.

`golden` is written by `Engine::refresh_golden_links` on every start, from
`ComponentConfig::golden`. It exists so that recovery outside this process needs no
parser — see [`boot-recovery-net.md`](boot-recovery-net.md).

### 7.2 Preflight preconditions

Checked before any download or change; any failure aborts cleanly with no
side effects:

- **Single-flight lock.** `updaterd` holds a lock file / socket so two triggers
  (or a retry) cannot collide. An update in progress reports "busy," never
  starts a second.
- **Phone-independence.** The robot pulls, so the update runs to completion even
  if BLE drops. Status is persisted and replayed to the phone on reconnect —
  the phone is never required to stay connected.
- **Clock sanity.** A Pi/eMMC board has no battery-backed RTC; a wrong clock
  fails HTTPS cert-date validation before any download. Require NTP sync (or a
  sane-clock check + bounded retry) as a precondition. minisign itself is
  time-independent.
- **Robot stopped.** We assume the app only offers updates while the robot is
  stopped/parked (motors safe). `updaterd` still does a light "safe to restart?"
  query to `robotd` and refuses if not — cheap insurance against restarting
  motor control mid-motion. "Not safe" covers walking, and a fetch, a walk to a place, a skill
  or a scripted move in progress (`robotd-design.md` §3.4). The background model refresh asks
  the same question before it has `robotd` reload, and waits rather than refusing.
- **No active remote session.** Restarting `robotd`/`mediad` mid-call is a bad
  surprise, so the check refuses while any WebRTC peer is connected, with
  `SESSIONS_CONNECTED` (16) rather than `PREFLIGHT_FAILED` so a client can
  tell it apart, and `interrupt_sessions` is the explicit confirmation. The count is `mediad`'s:
  the `consumers` it writes to `/run/mediad/camera.json` every second, read
  through `duck_ipc_proto::read_webrtc_peers`. A missing or stale file (over
  5 s) passes, because the check is a courtesy and must never be what refuses
  a recovery update. A request made over WebRTC by the only peer connected is
  not refused for its own presence: `mediad` sets `interrupt_sessions` on it
  before forwarding (`mediad/src/session.rs`, `Seat`). The rendezvous control
  lane carries no media, so it is counted as its client's peer only while the
  same remote session also holds the bridged video. A browser still
  negotiating counts from the moment `webrtcsink` adds it, until it gives up.
- **Disk space.** Storage is eMMC (finite, wear less of a concern than SD, but
  space still is). Verify free space for download + extract + `keep_previous`
  before starting.

### 7.3 Would this release orphan an installed unit?

`hooks/postinstall` installs the units a release ships and leaves them behind on a
rollback (§9). For a rollback that is right — the next successful update reinstalls
whatever it ships. For a **downgrade past the release that introduced a daemon** it is
not: the unit stays, its `ExecStart` names a binary the older release does not contain,
systemd fails it with `203/EXEC`, and since that daemon is in the derived restart set
the failed restart fails the update, which reverts. Observed on a board that resolved
to stable `0.2.0`, which predates `configd`.

So a candidate that lacks a binary some installed unit execs is refused —
`updater/src/orphan.rs`, `Error::WouldOrphanUnit`. It reads `/etc/systemd/system/*.service`
filtered to units whose `Exec*=` points into the component's `current` symlink: the live
directory is the only place an orphan appears, since it outlived the release that
installed it, and the filter is what keeps out units no release of ours shipped. Anything
it cannot parse produces no finding — refusing an update over a unit file the parser
merely did not understand is the worse failure.

Three placement decisions worth keeping:

- **Not preflight (§7.2).** Both preflight passes run before the artifact is downloaded,
  so the candidate's file list does not exist yet. This runs after extraction and before
  the swap, which is still "no side effects": staging is disposable, the boot counter is
  unarmed, `current` has not moved. It costs a download to find out.
- **Before the dry run returns**, because "will this downgrade work?" is what a dry run
  is asked.
- **No target is exempt**, unlike the `WouldDowngrade` guard which fires on `Latest`
  alone. That one is about a mirror serving a stale manifest; this one is about a unit
  that will not start, which does not care how the target was named — and `Ref` is how
  the case was observed.

Not on rollback, reset-to-golden or `select`: those move backwards deliberately and are
how a board gets off a bad release, so nothing that can refuse belongs in the recovery
path ([`architecture.md`](architecture.md) §1.1).

The refusal names the unit, the missing binary, and the way past it — remove the unit:

```
systemctl disable --now configd.service && rm /etc/systemd/system/configd.service
```

Deliberately not a `--force` flag. Removing the unit is what the operator means anyway,
since a board below the release that introduced a daemon should not be running that
daemon; it makes the situation true rather than overriding a check that says it is not,
and the next update that ships the unit reinstalls it.

## 8. Health gate & rollback

**Automatic rollback is off by default.** `[update_gate] auto_rollback` in `robotd.toml` turns it
on; `robotctl configure` has the row. Every path below that reverts without being asked — the gate
after `update apply`, `select` or `rollback`, the boot counter, and the boot check
([`boot-recovery-net.md`](boot-recovery-net.md)) — reads it at the moment it would act.

Off is the default because releases now reach robots as tested Yocto images. A separate daemon
update is the dev-board case, where someone is holding the robot. There, a revert nobody asked
for does more damage than a broken release left in place: it replaces the code under whoever is
looking at the robot, as the boot-counter incident below shows. This is a soft deprecation. The
code stays, tested and one setting away.

With it off, the gate still runs and still decides. A release that fails stays live, and the
outcome is `Stuck` with a reason that names the command that reverts it
(`robotctl update rollback <component>`). The trial is cleared, so the boot counter does not ask
again. The update log records it as `Stuck`, not rolled back, so `known_bad` does not blacklist a
release nobody reverted. Once the robot is moved to a release that sorts older, by that command,
a `select` or any other install, it counts as known bad like a release the gate rolled back, so
neither the unattended path nor a later `rollback` puts it back. Moving to a newer release reverts
nothing and leaves it out, so with `keep_previous = 1`, which prunes the release before it, a
`rollback` can still land on it. Once reverted, prune drops it instead, as it does a release the
gate rolled back, so the release before it stays the rollback target.
`updaterd` reads the key through `Config::robotd_config`, both layers, on every decision. Missing,
unreadable or not a bool reads as off.

- After apply, the new `robotd` must clear a **healthy flag** within a
  per-component timeout (motors ack, model loads, media pipeline inits).
- Belt-and-suspenders for hard hangs (not just clean failures):
  - `systemd` `WatchdogSec` on `robotd` so a hang trips recovery.
  - A **boot-counter** file `updaterd` inspects on start: if the last update never reached
    "healthy" across 2 boots, ask the robot and then decide. Covers both "started but sick" and
    "won't start at all."

    **The budget decides when to ask; the robot decides whether to revert.** Reaching the end of
    the budget means no apply ever confirmed the trial — and the usual cause is not a bad release
    but an apply killed before its gate ran, which is what happens when the release's own
    `hooks/postinstall` restarts `updaterd`. So the same three-way question the health gate asks:
    *healthy* commits, *degraded* commits, anything else reverts.

    Degraded commits for the reason §4's boot net gives for not being able to fix hardware: a
    `robotd` with no servo power fails identically on golden. Reverting there hides a hardware
    fault behind a software change, reverts the next release too, and — worst — replaces the code
    under whoever is holding the robot without saying so. That is not hypothetical: a board that
    had installed a branch build and paired a gamepad on it came back two boots later running the
    stable release, and every command afterwards ran against code nobody had asked for.

    What still reverts is what this net is for: `robotd` unhealthy, unreachable, or answering in a
    shape this `updaterd` cannot read.

    **And it asks the way the gate asks: polling, for the component's `health.timeout`.** Not one
    question. `robotd` answers "control loop has not completed a cycle yet" from the moment its
    socket opens until its first tick, and nothing orders `robotd.service` against
    `updaterd.service` — so a single question at boot lands in that window often enough, and a
    robot that is merely late reads as a release that failed. "Unreachable" is the same answer for
    the same reason: at boot, a socket that is not there yet and a `robotd` that is never coming
    back look identical, and only waiting tells them apart. The cost is paid on the boot that
    reverts: recovery runs before the socket is served (§4 of `restart-order.md`), so a `robotd`
    that never answers holds `updaterd` off `/run/updaterd.sock` for the whole timeout — 30s with
    the shipped config — instead of the two seconds a single question took.
- `keep_previous` (default 1) retained release dirs bound disk usage while
  always leaving a known-good target to roll back to. A `known_bad` release takes no slot and
  is removed at the next prune, or it would push out the good release `rollback` needs.

### 8.1 Minimum-version floor / kill switch

**Implemented**, including the part that makes it work: `check_interval` in config
makes the resident `updaterd` poll each source on a timer, and `auto_apply` decides what
that timer may install **without waiting for a client**. A scheduled pass is skipped
entirely while another update is in flight, and the first check is delayed after boot (the
network is often not up, and a fleet restarting together would arrive as a herd).

Leaving `check_interval` unset disables polling — and with it the floor, since a robot
nobody taps update on never learns a floor exists. `updaterd` warns at startup when
that is the case, and warns distinctly when `auto_apply` is set but has no timer to run it.

### 8.1.1 `auto_apply` — unattended update policy

| | |
|---|---|
| `off` | never; availability is logged, a mandatory release loudly |
| `mandatory` | **default** — only a release the floor marks mandatory. Ordinary ones wait for a client |
| `all` | every available release |

One ordered setting rather than a flag per urgency, so a config cannot express "apply
ordinary updates automatically but not mandatory ones" — auto-updating everything except
the releases published to rescue a broken fleet.

`mandatory` is the default because the alternative is a fleet stuck on a release we have
withdrawn. Ordinary releases wait because *when a robot restarts is its owner's decision*,
which is the decision the whole app-driven update flow exists to give them.

`all` is the canary and bench setting, and it is what makes §16.2's Tier 2 configurable:
lab robots that track `staging` and install each candidate. Shipping it to client robots
would take the restart decision away from them.

Whatever the policy, an unattended apply is an **ordinary** apply. It runs the same
preflight — so a robot that is walking or has a remote session refuses and retries at the
next interval rather than restarting under someone's hands — and the same health gate, so
a release that does not come up is rolled back. That is also why no maintenance window is
needed: `safeToRestart` is a better answer to "is now a bad time" than a clock is, and it
runs *before* any network access, so a busy robot costs nothing to skip.

**This belongs in the daemon, not in cron.** A systemd timer or crontab calling `robotctl
update apply` looks equivalent and is not: explicit applies deliberately bypass the
known-bad guard below, because an operator retrying a release may have fixed the cause.
An external timer would inherit that bypass and lose the protection — the wrong half of
each — and reintroduce exactly the loop the next paragraph exists to prevent.

**The unattended path refuses a candidate this robot already rolled back from**, or
reverted by hand after it was left `Stuck`, whatever the policy and even when the release
is mandatory. Without that guard, a broken release is a fleet-wide trap with no exit: check
says available → apply → gate fails → roll back → wait `check_interval` → repeat. Each
cycle re-downloads the artifact, rewrites the eMMC and restarts `robotd`, so every robot is
both unusable and wearing out, on battery, with no client involved to notice. Nothing in
the loop converges.

The guard is `known_bad`, derived from the journal's *latest* outcome per version (for a
`Stuck` release, with a later move to an older one), so it self-clears if the release ever
does succeed. It applies **only** to the unattended path: an explicit `robotctl update
apply` still retries, because an operator may have fixed the cause and refusing them would
remove the obvious way to check. When the guard fires it logs at `error` — a robot stuck
below a mandatory floor needs a fixed release, and that should be loud.

The test for this counts attempts in the journal rather than checking the live version: after
every cycle the symlink is back on the good release, so the robot's *state* looks correct even
while the loop runs.


The manifest's `min_supported` lets us force robots off a known-bad release
even under "latest-for-all" (where a robot otherwise only updates when tapped):

- On check/start, if the running version `< min_supported`, the update is
  **mandatory** — `updaterd` applies it without waiting for a tap (and the
  running bad version can be refused).
- A blunter **kill switch** (a signed "version X revoked" statement) is the same
  mechanism escalated. Being signed means an attacker cannot *forge* one — but see
  §8.4: a signature says an artifact is **ours**, not that it is **current**, so
  signing alone does not prevent replay of an old genuine manifest.
- Ship the field in the schema now (§5.3); it can't be retrofitted later.
- `min_supported` only takes effect once a robot successfully fetches a manifest
  carrying it. It is therefore a *remediation* tool, not a defence: a robot cut
  off from updates never learns the floor exists.

### 8.2 Golden release & recovery

- Keep one known-good **golden** release that is *never pruned* (separate from
  the `keep_previous` rotation).
- If both current and previous fail to come up healthy, fall back to golden and,
  failing that, a minimal **recovery mode** that can still reach the network and
  re-fetch. The robot must always be able to phone home rather than require an
  RMA / truck roll.

### 8.3 On-device update log, and the run transcript

Persist the last N update attempts (timestamp, channel, from→to version,
outcome, error) to disk, retrievable over BLE/HTTP. This is the first thing
support needs when a client reports "update failed."

The log answers *that* an attempt happened and how it ended. What it cannot answer is what the
attempt **did**, and that question has one honest home too.

**Why not the journal.** `updaterd` logs its notable events to systemd, and for watching an
update happen that is the right place — `journalctl -f` needs no machinery. It is the wrong place
to *keep* them. `/var/log` on this board is a zram device, so the `Storage=persistent` drop-in
buys survival of a clean reboot and not of a power cut — and the updates anyone needs this for
are disproportionately the ones that end in a power cut. That is the same argument that put the
update log outside the journal in the first place; the transcript is its second application.

Worse, the phase timeline was never in the journal at all. Phases were emitted only as
`update.progress` notifications, so the state machine's own account of itself existed for exactly
as long as a client held a socket open, and a `robotctl update apply` that nobody watched left an
outline with the middle missing.

**What a run records.** One file per run, `runs/<id>.jsonl` in `state_dir`, `fsync`ed per line
under the same rule as the log — outside every `install_dir`, so a swap or a rollback cannot
destroy the account of the swap or the rollback (§5.7):

- the run's opening: the target as the caller named it, the source, what was live, and who asked,
  from `SO_PEERCRED`;
- the manifest that passed its signature check — version, hash, size, URL, **which** trusted key
  admitted it, and the revision it was built from;
- every phase boundary, with a detail where there is one, and therefore the time each took;
- hook output verbatim, with its exit code, on success as well as on failure;
- each unit restarted, reloaded or deferred, and what systemd said;
- the health gate's verdict, which is what decides commit against rollback;
- how it ended.

A log entry carries the run number, so the two compose the way `git log` and `git show` do:
`robotctl update log` is the index and `robotctl update show` is the detail.

**Recording never fails an update.** Every write is best-effort and reports failure to the
journal. An update that completed and lost its diary is strictly better than one abandoned to
keep the diary honest.

**Runs that end elsewhere.** A daemon update restarts `updaterd` itself, so its transcript stops
mid-flight by design and the verdict arrives minutes and a reboot later, from the boot-counter
trial. That revert opens a **run of its own** rather than reopening the first — the first process
is gone and cannot append. The pairing is legible instead: a transcript with no `ended` is a run
whose verdict is elsewhere, `show` says so where the verdict would have been, and the next run is
that verdict. The rescue-to-golden path, performed by a shell script before `updaterd` starts,
gets a thin run reconstructed from the breadcrumb it leaves, marked as second-hand.

**Bounds.** Twenty runs kept, 4000 events and 2 MiB per run, 64 KiB per event. Past a cap the
writer stops and records how much it dropped, and the ending is written regardless — a transcript
missing its tail must not read as a run that stopped there. `hooks::MAX_OUTPUT` already bounds the
largest contributor at 8 KiB per hook, so an ordinary daemon run is a few kilobytes.

**The journal is spliced in by the client, not the daemon.** `robotctl update show` runs
`journalctl --utc` over the run's window, scoped to the units the run itself says it touched, and
appends it. Reading the system journal is a privilege `updaterd` has and should not lend out over
a socket whose read side is deliberately ungated — and it is the half that covers the *other*
daemons, which the transcript never sees. An operator without journal access gets the transcript
plus the command to run for the rest.

### 8.4 What signatures do and don't buy: downgrade and freeze

A minisign signature proves an artifact **came from us and wasn't modified**. It
says nothing about *when* it was published or whether it is still current. Two
attacks survive a perfectly valid signature, and they are the standard pair for
any signed-artifact scheme:

| | What it is | Status |
|---|---|---|
| **Downgrade / rollback** | Serve an *older, genuinely signed* manifest so robots walk backwards onto a version we withdrew | **Fixed** |
| **Freeze** | Serve the *current* manifest forever, so robots never learn a fix exists | **Open** (§8.4.2) |

Both are reachable by anyone who controls what the robot fetches: a stale or
reverted CDN/mirror, a cached proxy, DNS interception, or a hostile local network.
Neither requires a stolen key.

#### 8.4.1 Downgrade — closed

`updaterd` refuses a candidate older than what is installed when the target is
"whatever is latest":

- `Target::Latest` → refused with `WOULD_DOWNGRADE`. `check` reports it as
  incompatible rather than offering it as an available update.
- `Target::Exact` → **allowed**. That is how a targeted revert works, and it is a
  deliberate operator action which a mirror cannot induce.
- `rollback` and `reset-to-golden` move backwards by design and use already-installed
  releases, so they never consult a manifest at all.

The asymmetry is the point: the guard blocks what an *attacker* can cause while
leaving what an *operator* can choose.

#### 8.4.2 Freeze — open, needs a decision

Nothing currently distinguishes "there is no update" from "someone is preventing
me from seeing one". A robot pinned at a vulnerable version indefinitely is the
realistic harm — the same version it is already running, so no integrity check
fires.

Options, cheapest first:

1. **Signed manifest expiry.** Add `not_valid_after` (a timestamp) to the
   manifest; refuse a manifest older than that and surface "update metadata is
   stale" in the app. Cost: publishing becomes time-bound — CI must re-sign the
   `stable` manifest on a schedule even when no release changes, or every robot
   starts warning. Also depends on the robot's clock, which is exactly what
   §7.2's clock check exists to distrust.
2. **Monotonic manifest counter.** A `sequence` that only ever increases;
   robots record the highest seen and refuse anything lower. Detects *rollback* of
   metadata robustly without any clock dependency, but does **not** detect freeze
   (a replayed current manifest has the expected sequence).
3. **Report staleness rather than enforce it.** Record "last successful manifest
   fetch" and surface it in `status`/the app: "last checked 47 days ago". Detects
   nothing cryptographically, but makes a frozen robot *visible* to its owner and
   to support. No publishing burden, no clock dependency.
4. **Phone-home** (§17). A robot that reports in lets *us* see which robots have
   stopped checking — the only option that detects freeze centrally rather than
   per-robot. Requires backend.

**Recommendation: (3) now, (1) when there is a release cadence to hang it on.**
Staleness reporting is nearly free, has no failure mode of its own, and converts a
silent attack into a visible one. Expiry is the real defence but its operational
cost — a re-signing schedule that, if missed, warns the entire fleet — is not worth
paying before the publishing pipeline is routine. (2) is cheap but solves a problem
§8.4.1 already covers at the version level.

**(3) is built.** `update.status` carries `last_checked` per component, and `robotctl health`
says when the update source last answered and warns once it has been quiet for a week. Only the
source's latest counts, signed and for the right channel, so a failed fetch, a manifest that does
not verify and a `--from` directory all leave it where it was. As the option says, it makes a robot
that cannot reach its source visible, and not one being fed an old signed manifest; that is still
(1).

**A source that has never answered is the warning, not the silence.** A board that has been
blocked since it was provisioned has nothing recorded — which is also what an `updaterd` older
than `API_LAST_CHECKED` sends. `robotctl health` tells the two apart by the API version in the
`hello` it already has, and warns on the first: a robot that has never reached its source is the
worst case this report exists for, and reading it as "no news" prints what a healthy robot prints.

**Each check is recorded too, answered or not, with why it failed.** Nothing recorded was still two
states: checks that fail, and an `updaterd` that has not run its first one — every board for the
minute after it starts, including right after the update that brought the record in, which warned
that the source had never answered. `check-attempts.json` holds the last check per component and
`update.status` carries it as `last_check_attempt` (`API_CHECK_ATTEMPT`). No attempt yet is a line,
not a warning; attempts that failed are the warning, and it gives the error rather than pointing at
the journal. An attempt is recorded under any clock, unlike the answer: a board whose clock has not
synced is the one failing TLS, and dropping its attempts would read as one that has not checked.

`robotctl update check` runs a check at once, and `robotctl health --check` runs one per component
before reporting. It is a flag, not the default, because the login banner runs `health` and would
otherwise wait on the network at every ssh.

**It does depend on the clock**, unlike the option as listed above — a recorded time is only
meaningful against the one reading it. Both directions are handled where they land rather than
trusted: a time below §7.2's clock floor is not recorded at all (a board with no RTC, on a
`local_dir` source that needs no TLS to answer, would otherwise report fifty years of silence the
moment NTP arrives), and a time *ahead* of the reader's clock is reported as unknown and warned
about rather than clamped to "just now" — a board whose clock was corrected backwards after a
check would otherwise read as freshly checked for good, since only a successful check replaces the
record.

**Explicitly accepted for v1:** a robot whose network is hostile can be prevented
from updating. It cannot be made to *downgrade*, install an artifact we did not
sign, or install one that fails its health gate. Those are the properties we
actually rely on.

## 9. Post-install hooks

Same idea as dpkg `postinst`, but the hook ships **inside the (signed) tarball**,
so no unsigned code ever runs. Rust binary or shell script — the engine just
`exec`s it.

**Contract**
- Runs *after* the symlink swap, *before* `apply`. (A `pre_install` hook, if
  present, runs before the swap.)
- The pre-install hook gets a longer ceiling than the post-install one — ten minutes
  against two. It is the hook that installs what the release needs and the board may not
  have (ONNX Runtime; the GStreamer stack for `mediad`, which is around 100 MB of apt on a
  board that has never had it), and it can afford the minutes precisely because nothing has
  been swapped: the old release is still live and serving, so a long pre-install is a slow
  update rather than a robot in an unclear state.
- Non-zero exit ⇒ failed update ⇒ rollback.
- Environment provided (absent values are **omitted**, not set empty, so a hook can
  tell "first install" from "unknown"):
  - `UPDATE_COMPONENT` / `UPDATE_CHANNEL` — the component name; both are set, same value
  - `UPDATE_NEW_VERSION`, and `UPDATE_OLD_VERSION` when there is a previous release
  - `UPDATE_RELEASE_DIR` — the release being installed, `<install_dir>/releases/<ver>/`.
    **This is what a migration usually wants**, and it is also the hook's working
    directory.
  - `UPDATE_INSTALL_DIR` — the component *root*, e.g. `/opt/robot/daemon`
  - `UPDATE_NEW_SCHEMA_VERSION`, and `UPDATE_OLD_SCHEMA_VERSION` when known
- Hooks run with a **cleared environment** plus a fixed `PATH`, so behaviour doesn't
  depend on how systemd happened to invoke `updaterd`.
- Output is captured and truncated, and reaches the update log either way: on failure
  inside the error, on success line by line (`updater/src/hooks.rs`). It is logged on
  success because the pre-install hook's report — which plugins, which runtime, whether
  this board has an NPU — is the answer to "what can this robot actually do at this
  release", and a `journalctl -u updaterd` grep for it once came back empty on a board
  where the hook had plainly run.
- Typical uses: installing what the release needs and the board may not have (§9.1),
  config-schema migrations, `udev`/permission tweaks, data conversions across
  `schema_version` bumps.

### 9.1 If a fresh install does it, the hook does it

**A release is not installed until everything it needs is on the board.** Shipping a file
into the release directory is not installing it; shipping a script into the release
directory is not running it. The hook is the only thing that runs on every board on every
update, so it is where "this board must have X before this release works" belongs — not in
a provisioning script that ran once before X existed, and not in a human's memory.

**The question is not whether the release needs it. It is whether a fresh install does it.**
"Needs" is a judgement, and it has already let a case through: a snippet that puts the robot's
name in the shell prompt is not something a release *needs*, so it went into `install.sh` and
nowhere else, and no board that has only ever updated has it. Ask the mechanical question
instead — **does
`scripts/install.sh` write this file or run this command?** — because that one can be answered
by grepping a single file, and because a board that is not brand new gets exactly what the
hooks do and nothing else.

This has now been got wrong four times, in four different shapes:

1. **Units.** A release that added a daemon put its `.service` inside the artifact and
   nowhere systemd looks. `btd` failed with `203/EXEC` on a board where the release was
   complete and correct, and `on_apply` could not restart a unit that did not exist yet.
   `docs/project/install-path-gap.md` is the write-up; `hooks/postinstall` is the fix.
2. **The GStreamer stack and the 3A engine.** Provisioning installed them, so boards
   provisioned before they existed did not have them, and neither did a board whose plugins
   were older than the release was built against. `hooks/preinstall` runs the release's own
   `setup-gstreamer.sh` and `setup-rkaiq.sh` on every update, which is what closed it.
3. **The NPU.** The branch that added the duck detector wrote `setup-npu.sh`, packaged it
   into the release beside the model — and never called it. Every board would have shipped
   a detector that could not reach the NPU until somebody SSH'd in, and the way you find
   that out is `rknn_init` returning a number.
4. **The login shell.** `install.sh` grew a `/etc/profile.d` snippet putting the robot's name
   beside the hostname — `microduck@radxa-zero3 (coincoin):~$` — so that three ssh windows to
   three ducks are not three identical prompts. Nothing else installs it, and `install.sh` is
   not packaged into a release, so no hook *could*. A board provisioned before it was written
   took every update since and never got it; the way you find that out is `ls: cannot access
   '/etc/profile.d/robot-name-prompt.sh'` on a board whose release contains the feature.

The shape is the same every time: the work was *done*, and the thing that makes the work
reach a board was left out. It is invisible in review, because the diff that adds the
script looks complete.

The fourth adds a way it can look *right*. Its two neighbours in `install.sh` — the login
banner and the `robotctl` completions — have the same gap and are older, so the surrounding
code read as the pattern to follow. Three functions in a row that only a fresh install runs
are not a precedent; they are three instances.

**Corollaries.**

- **Anything `install.sh` does to a board, a hook does too.** The other three are instances of
  this one, and its direction is the one the mistake is actually made in: a step is added to
  `install.sh`, where it is easy to test on the board being provisioned anyway, and the update
  path never learns about it. `install.sh` is not in the artifact and a hook cannot call it, so
  the shared step belongs in a `scripts/setup-*.sh` that both run — which is what
  `setup-gstreamer.sh` and `setup-login.sh` are.
  `every_install_sh_step_reaches_an_updated_board` reads `install.sh`'s call sites and fails
  unless each is either performed by a hook too or written down, with a reason, as something only
  a fresh install does. It is a forcing function rather than a proof — the escape hatch is a line
  in a table — but all four instances would have had to argue for that line, and none of them
  could have.
- **A hook step must be idempotent, and it must be cheap when there is nothing to do.** The
  first because it runs on every board on every update rather than once, so "already done" is the
  normal case and not the exception. The second because the cost is paid on every update for
  ever: a step that takes ten seconds on a board that already has everything is ten seconds added
  to every future release, and the hook phase grows by one step per feature while the budget does
  not move. The budgets are 600s for pre-install (`UPDATE_MAX_SILENCE_SECONDS`, a contract with
  every client — it is the longest an apply may go silent) and 120s for post-install, shared with
  the units, the accounts and the restart. The shape that works is a stamp: `setup-npu.sh` writes
  the runtime version to `/usr/lib/librknnrt.version` and compares it, `setup-gstreamer.sh`
  compares a stamp and two `dpkg -s` calls, and both do nothing measurable on a board that is
  already set up.
- **A script the hook runs must be packaged.** `every_script_the_hooks_run_is_packaged`
  reads `script=scripts/…` assignments out of both hooks and fails the build if any
  packaging site omits one.
- **What a script needs must travel with it.** `setup-rkaiq.sh` compiles an LD_PRELOAD
  shim from a C file beside it; `setup-npu.sh` compiles a device-tree overlay from a `.dts`
  beside it. Each has a test saying so, because the failure is silent: the script runs, it
  cannot find its source, and the update succeeds with one warning in a log.
- **Optional hardware is never fatal.** Non-zero from a hook fails the update and rolls it
  back, so a hook may only fail for things that mean the release is not installable. A
  board with no camera, no Bluetooth adapter or no NPU is still a robot; those install
  steps say what was lost, name the command to retry, and return success.

**This is what the split between provisioning and updating is for.** `provision.sh` and
`install.sh` set up a new board, and they run once. Every board provisioned before a thing
existed is fixed by an ordinary update — which means a release may assume nothing about when
its board was provisioned, and a setup step that only provisioning performs is a step half the
fleet will never get.

## 10. Reusable, config-driven engine

The engine is identical across robots; each robot ships a config declaring its
components. Adapting to a new robot = new config + new signing key + (maybe) a
new health probe.

The authoritative, parse-tested example is
[`updater/updater.example.toml`](../../updater/updater.example.toml) — a unit test
parses it, so it cannot drift from the code. Abridged here:

```toml
# /etc/robot/updater.toml
trusted_keys_dir = "/etc/robot/trusted_keys"   # a *set* of keys (§5.4)
state_dir        = "/var/lib/robot/updater"    # must be outside every install_dir

[component.daemon]
install_dir   = "/opt/robot/daemon"
keep_previous = 1
golden        = "1.0.0"

[component.daemon.source]
type       = "github_releases"
repo       = "ORG/robot-daemon"
tag_prefix = "daemon-v"

[component.daemon.on_apply]
action = "restart"
units  = ["robotd", "mediad"]                  # never updaterd or btd — see §4

[component.daemon.health]
probe   = "socket"
path    = "/run/robotd.sock"
timeout = "30s"

# One component per model — each versions independently (§5.5).
[component.model-walk]
install_dir   = "/opt/robot/model/walk"
keep_previous = 3

[component.model-walk.source]
type     = "hf_hub"
repo     = "ORG/gait-walk"
revision = "main"

[component.model-walk.on_apply]
action = "reload"                              # never drops motor control
unit   = "robotd"
signal = "SIGHUP"
```

Config is validated on load and `deny_unknown_fields` is on, so a typo fails
loudly rather than silently disabling the setting it was meant to change. Notably
refused: `state_dir` inside an `install_dir` (a swap would destroy the update log),
two components sharing an `install_dir`, relative paths, and `keep_previous = 0`
with no golden (no rollback target).

Two optional per-component guards reject a signed but unsuitable artifact:

```toml
[component.daemon]
# Alongside source, install_dir and on_apply:
required_files = ["bin/robotd", "bin/mediad"]
max_artifact_bytes = 134217728 # compressed bytes, inclusive
```

`max_artifact_bytes` requires a declared `size` in the signed manifest. Both `check`
and `apply` refuse a missing or over-budget size before fetching a new artifact;
an already-installed version needs no download and bypasses this budget.
`apply` also checks the downloaded file's actual size before extraction. This is
an installation budget, not a per-transfer streaming limit: an underreported
artifact is refused after download. The HTTP source's transfer limit and the
global `max_uncompressed_bytes` / `max_archive_entries` extraction limits still apply.

`required_files` is checked after verified extraction, before either hook or the
live swap, including for a dry run. Entries must be nonempty relative file paths
without `..`; directories and links resolving outside the extracted tree do not
satisfy them. `check` does not download or inspect the archive, so it cannot verify
this file list. A refusal leaves the installed release in place and removes staging.

Omitted settings disable their respective guards. The shipped `deploy/updater.toml`
enables `required_files` for every daemon release binary, including tools that no
systemd unit executes; `xtask` tests keep that list matched to all packaging recipes.
`max_artifact_bytes` remains unset. The installer pairs this config with its release
through `DUCK_CONFIG_REF`, so the updater understands the shipped keys. When overriding
that ref or adding these keys to an existing config, use an updater that understands
them; older updaters reject unknown fields.


Note the model uses `reload` (SIGHUP → re-mmap weights) rather than `restart`,
so motor control is never dropped for a model swap. Per-component `on_apply` is
what makes this natural and is a core reason the two channels stay separate.

Shared across robots: engine, minisign pipeline, phone/BLE trigger protocol,
rollback logic. Per-robot: the config file, the signing key, health probes,
hooks. It's a small binary + a schema, not a framework.

## 11. OS updates: `os.*`, on the boards that have slots

This section was "deliberately out of scope", and on an Armbian board it still
is: one root filesystem, so nothing to switch to, and the mitigations stand —
`unattended-upgrades` for the Debian security pocket, a re-flash for anything
bigger, and a tarball that asks as little of the base OS as it can.

A board flashed with a `microduck_yocto` image is different. It has two root
filesystem slots, A and B, written by RAUC; and the image ships
`microduck-osupdate`, which fetches a signed bundle from the channel the board
follows, installs it to the slot not booted, reboots into it, and on the next
boot records whether it came up. The bootloader boots the old slot again if the
new one does not pass the health check. All of that is the image's —
`microduck_yocto`'s `docs/agents/rauc.md` owns it.

What lives here is the trigger. `updaterd` serves four methods for it
(`API_VERSION` 46), and each one runs the script rather than re-implementing it,
so the phone, `duckctl`, the image's LAN page on port 8090 and a shell on the
robot all drive one updater:

| Method | Gated | Does |
|---|---|---|
| `os.status` | no | the script's `status`: each slot's build, the channel's newest, phase, progress, `last_result` |
| `os.check` | no | asks the channel; `BUSY` while an update runs |
| `os.apply {build?}` | yes | the channel's newest, or a named build (older ones allowed); answers once the download is under way |
| `os.switch` | yes | reboots into the other slot, downloading nothing — the undo; only a slot RAUC last saw good |
| `os.set {auto_updates?, ring?}` | yes | the owner's switch for automatic updates, and the early ring (`API_VERSION` 73; below) |

Why not a component of `update.*`: a component is a store of releases swapped
by a symlink, with `golden`, units restarted on apply and a health gate run by
this engine. A slot has none of those, and its rollback is a reboot. Forcing it
in would bend the engine for both.

The two mutating calls take the engine lock (`BUSY` beside a daemon update —
an OS update must not reboot the board halfway through a swap) and pass the
same preflight as an apply: the robot is not moving and nobody is watching it
remotely, `interrupt_sessions` lifting only the second. The clock check applies
to `os.apply` alone, since a switch makes no HTTPS request. The work runs as the
transient unit `microduck-osupdate-apply`, the one the 8090 page starts too, so
each path sees the other's update as running. `os.apply` gives the engine lock
back once the update is under way; what keeps the reboot out of a swap from then
on is the script, which holds `/var/lib/robot/updater/update.lock` with `flock` from
its checks until it asks for the reboot, so an install, rollback, select or reset
from any path answers `BUSY`, and an OS update finds a running swap the same way.
It must stay a `flock`: an `fcntl` lock does not conflict with one. On top of
that, `updaterd` asks systemd whether that unit is running before a swap, so the
refusal says an OS update is the reason and the scheduler holds its update
until the next check rather than logging a failure.

`os.apply` answers once the phase is past the script's checks, so a refusal the
script makes at once — the build is already running, the channel has no
manifest — is an error rather than a phase that turns `idle` a second later.
The rest is the client's to follow: poll `os.status`, expect the link to drop
at `rebooting`, and read `last_result` after the reboot.

Routing: `btd` permits all four (§4.1's argument for `update.apply`, and the
switch is the rollback), and so does `mediad`. Its transport has no
authorisation of its own, but neither does the image's page on port 8090, which
takes the same two mutations from the same LAN; through `mediad` they at least
pass `updaterd`'s lock and preflight. The reboot drops a WebRTC session as it
drops a BLE link, and the client rides it out the same way. Another peer's call
is what the session check (§7.2) protects: with anyone else connected the
update is refused, and the client asks again with `interrupt_sessions` once its
user has agreed to drop them. A board with
no script answers `NOT_SUPPORTED` (15). `updaterd`'s periodic check does not look
at the channel.

Unattended OS updates are the image's too: from the stable after 1.4.2 a timer
asks Pollen's hawkBit fleet server once per boot and installs what it assigns,
without rebooting, so the update starts at the next boot (`microduck_yocto`'s
`docs/agents/hawkbit.md` owns it). `os.set` is the owner's say over that, and
only that: `auto_updates: false` keeps the robot on the build it runs — for a
demo that must not change over several boots, or an owner who updates by hand —
and puts back an update already waiting for the next boot; `os.apply` keeps
working. `ring` joins `alpha-tester` or `beta-tester`, the early rings of the
fleet's rollouts, or `none`. Both take effect at the robot's next check, and
`os.status` reads them back as `auto_updates` and `ring`. It is gated like
`update.pin`, which is the same kind of decision; it takes no engine lock, and
turning updates off while an OS update runs is `BUSY`, since the script would
put back the update it is installing. An image whose script predates the switch
answers `NOT_SUPPORTED`, and its `os.status` has neither field.

Known gap, carried from the script: the channel's manifest is unsigned, so
whoever can write the bucket can point a robot at an older, validly signed
bundle. RAUC still refuses any bundle we did not sign.

### 11.1 Peripheral / MCU firmware — out of scope

Sub-board and servo firmware is flashed **at production**, not in the field. Not
an OTA component; no provision made for it. (Should that ever change, it would be
a component whose `on_apply` flashes over the motor bus — materially riskier,
since rollback means re-flashing rather than a symlink swap.)

## 12. Alternative considered: apt / dpkg (own signed repo)

Still worth keeping on the table, especially for the **daemon** channel on Debian:

**Pros**
- Signing (GPG), atomic install, versioning, and **maintainer scripts**
  (`preinst`/`postinst`/`prerm`/`postrm`) — the post-install hook we want — all
  for free and battle-tested.
- Standard Debian tooling; easy to reason about; `apt` handles dependencies.

**Cons for our case**
- No health-gated rollback and no clean "roll back to previous version"
  out of the box; we'd build that on top anyway.
- Awkward for shipping the ML model as a plain versioned asset.
- Doesn't carry the phone-trigger / progress IPC — still needs wrapping.
- **Portability:** won't exist on a future non-Debian robot (Yocto, etc.),
  which cuts against the "common tool across robots" goal.

**When apt would make sense:** if we decide the fleet is Debian-only for the
foreseeable future and we're willing to give up automatic health-gated rollback
(or drive rollback via pinning `apt install pkg=old`), an own signed apt repo is
a legitimately simpler path for the daemon binary. The model would still want a
side channel. Recommendation: start with the custom Rust engine for portability
+ rollback; revisit apt if the Rust engine's maintenance cost ever outweighs its
benefits and the fleet stays Debian-only.

## 13. Phone / BLE trigger protocol (sketch)

`btd` exposes two GATT characteristics per channel (or one with a channel field):
- **Trigger** (write): `{ "cmd": "check" | "apply", "channel": "daemon", "version"?: "…" }`
- **Status** (read/notify): `{ "channel", "state": idle|checking|downloading|applying|healthy|failed|rolled_back, "progress": 0-100, "version", "error"? }`

`btd` forwards to `updaterd` over the unix socket and mirrors its status back.
Payloads never traverse BLE.

## 14. Implementation sketch

`updaterd`, a small Rust binary (~a few hundred lines of logic):
- `reqwest` — download (with resume/retry) + GitHub API for latest-tag lookup.
- `minisign-verify` — signature verification.
- `tar` + `zstd` — extract.
- `serde` / `toml` — config; `serde_json` — manifests.
- Atomic symlink swap via `rename(2)`; health poll over the existing unix-socket IPC.
- systemd integration: `Type=notify`, `WatchdogSec`, unit templating.

CI (per channel):
1. Build artifact (optionally via `cargo-dist`).
2. `minisign -S` the artifact and the manifest.
3. Create a GitHub Release tagged `daemon-vX` / `model-vX` with the artifact,
   `.minisig`, and `manifest.json` as assets.

## 15. Good neighbors (in scope)

Cheap additions that slot into the same IPC / engine and pay off:

- **Reusable health self-test module.** One probe (motors ack, model loads,
  media inits) called by two callers: at boot, and post-update as the health
  gate. Single source of truth for "is the robot OK."
- **`robotctl` local CLI.** A thin client over `updaterd`'s unix socket — same
  role as `btd`, different transport; it holds no update logic of its own. For
  support, field recovery, and CI.
  Commands are namespaced (`robotctl update …`) so later namespaces are additive:
  `check`, `apply [--version|--dry-run]`, `rollback`, `reset-to-golden`,
  `select` (how a model bundle is switched), `pin`, `status`, `log`, `watch`.
  Only the `update` namespace is implemented.
- **Dev sideload path.** Accept an artifact signed with a distinct **dev key**
  (present in the trusted set but gated behind a flag / dev build) so the team
  can flash local builds without touching prod signing (see §5.4).
  **Built.** `robotctl update apply --from <dir>` overrides the source for one call,
  so the release comes off a directory on the board while everything else about the
  apply is unchanged — preflight, signature, hash, compatibility, health gate,
  auto-rollback. `scripts/dev-push.sh` is the whole path: cross-compile, package,
  sign, copy, apply. Two things it does *not* do, both deliberate: it is not
  `updaterd install --from`, which forces `on_apply` and the gate off and therefore
  cannot be used on a live release; and it does not relax verification, which is why
  it needs a dev board (§5.4) rather than a flag that skips a check. The
  downgrade guard stands aside for `--from` for the reason it stands aside for
  `--version` — an operator naming a directory is not a mirror that has gone
  backwards, and a local build is a prerelease that sorts below whatever the board is
  running, so guarding it would refuse every push.
  One constraint on the directory, and it is systemd's rather than the engine's:
  `updaterd.service` sets `PrivateTmp=yes`, which gives the unit its own `/tmp` **and**
  its own `/var/tmp`, so a release copied to either from a shell is not the one the
  daemon reads. That is why the sideload directory lives in the board user's home and
  why `Check::SideloadDir` exists — without it the failure is a missing manifest in a
  directory whose `ls` lists it, which is unfalsifiable from the outside.
- **BLE provisioning security.** Adjacent but important: wifi credentials pass
  over BLE during setup. That characteristic must be paired + encrypted, or it's
  a credential leak. Update artifacts are signed so a spoofed *trigger* is
  low-risk, but *provisioning* writes must be authenticated. Confirm `btd`
  already enforces this.

## 16. Release testing & confidence

**Motivation.** On a previous robot, releases were validated by hand — manually
revert to a known version, manually apply the new one, manually check. Too much
room for human error. Design goal here: **make the update path scriptable and
auto-tested so shipping to clients is a *decision*, not a manual procedure.**

Key framing: the bulk of that human-error surface (revert → apply → verify)
lives in the update *mechanism*, which is pure software and testable in CI with
**no hardware**. Only genuinely hardware-dependent behavior needs a real board.

### 16.1 Design for testability

- **Real code path against test artifacts.** `updaterd` reads its source/manifest
  from config, so tests point it at a local dir or a `staging` channel and drive
  the *exact production code* — no mock updater that drifts from reality.
- **Scriptable, idempotent primitives** (via `robotctl`, §15):
  `apply --version X`, `rollback`, `pin <version>` / `unpin`, `model select`,
  **`reset-to-golden`**. The previous pain was the absence of a clean "go to
  exactly this version" command — these are it. All **non-interactive**: no
  prompts, nothing for an operator to answer wrongly.
- **`--dry-run`:** run fetch / verify / compat / space checks and stop before
  the swap.
- **Fault-injection hooks:** flags to force a failing health probe, a corrupt
  artifact, a non-zero hook, or a kill mid-swap — so rollback is *tested*, not
  assumed.

### 16.2 Two test tiers

**Tier 1 — mechanism tests (CI, no hardware, fast).** Run on every PR; this
alone removes most of the manual-revert risk. Cover automatically:

- signature valid / invalid / wrong-key → accept / reject
- hash mismatch → reject
- `min_hw_rev` / `model_api` incompatible → refuse with clear status
- older-but-validly-signed manifest offered as "latest" → refused as a downgrade
  (§8.4.1), while an explicit `--version` downgrade is still allowed
- `rollback` never lands on the release that just failed, nor on one the log
  records as rolled back
- boot-counter trials are per-component: one component's transition must not
  consume another's budget
- **robot-specific state preserved** across update *and* rollback: calibration,
  generated assets, learned state, user prefs all intact (§5.7)
- healthy update → commit + prune
- failing health probe → auto-rollback; robot healthy on the *old* version
- hook non-zero exit → rollback
- **kill -9 mid-swap / simulated power loss** → consistent state on restart,
  never a half-live release
- disk full → abort before any change
- concurrent triggers → single-flight; second reports busy
- **`robotd` absent / crash-looping** → `btd` and `updaterd` still serve; update,
  rollback and reset-to-golden all complete (§4.1). Include a "recover from a
  deliberately broken release" test — it exercises the path that matters most.
- `robotd` IPC hangs (socket open, no reply) → timeout, not a stall
- version matrix: upgrade A→B, skip A→C, rollback B→A, migration across a
  `schema_version` bump

Tier 1 drives the engine with an in-process `FakeRobot` implementing `RobotClient`. That
is the right way to test the engine's *decisions* — a fake can be unhealthy, hung or
absent on demand, none of which is easy to stage for real. But it never serialises
anything, so it cannot see the wire at all.

**Tier 1b — against a real `robotd` process** (`robotd/tests/updater_gate.rs`, still CI,
still no hardware) closes that. It spawns the actual binary and lets the real
`SocketRobotClient` talk to it over a real unix socket: every method the engine calls must
come back in the shape it parses, an update must gate and commit, and `robotd --unhealthy`
must revert the *content* behind `current`, not merely the symlink.

Nothing else covers this. The protocol crate's own round-trip tests cannot detect skew,
because both sides share the struct; a `dispatch`-level unit test in `robotd` catches a
changed reply shape cheaply, but only a real process exercises the socket itself.

**Tier 2 — on-device acceptance (canary robots).** Hardware-dependent behavior
(gait, motors, media) needs real boards. Keep a few **lab/canary robots** that
track `staging`, auto-update on each candidate, run a scripted acceptance test
(motor sweep, gait smoke test, media init, health self-test), and report
pass/fail + the update log. Repeatable because reset-to-golden and
`apply --version` are scriptable.

### 16.3 Channels & promotion

**Implemented** as three GitHub Actions workflows plus a `cargo xtask` publisher
(`.github/workflows/`, `xtask/`):

| | |
|---|---|
| `ci.yml` | fmt, clippy, tests, plus `board-test.sh` — the only job that proves the binaries run on aarch64 Linux |
| `release.yml` | on a `daemon-staging-v*` tag: cross-build, package, sign, **verify with the robot's own code path**, publish a prerelease |
| `promote.yml` | manual: re-sign a *stable* manifest, copy the validated artifact onto the stable release, retire staging |

The publisher is a Rust `xtask` rather than a shell script for one reason: it reuses the
exact `minisign`, `tar`, `zstd` and `sha2` crates the updater verifies with. A shell
version would depend on separately-installed binaries whose behaviour could drift from
what the robot accepts — the last place a difference should be able to hide. It also
links the *full* `minisign` crate (which can sign) while the daemon links only
`minisign-verify` (which cannot).

Three properties worth stating, because each is asserted rather than assumed:

- **Promotion never rebuilds.** The stable manifest carries the staging `sha256`, and
  promotion copies the staging artifact onto the stable release after checking that
  digest, so the bytes clients receive are the bytes the canary validated; a test asserts
  the digest is unchanged.

  The manifest used to point back at the *staging* release rather than copy, on the
  reasoning that one set of bytes cannot diverge while two can. What that overlooked is
  that the robot verifies `sha256` before installing, so a diverged copy could never
  install silently — while a stable channel whose artifacts live under a tag named like
  scaffolding is one cleanup away from breaking. It broke: deleting the
  `daemon-staging-v0.1.x` releases left `daemon-v0.1.0`, `v0.1.1` and `v0.1.4` correctly
  signed and pointing at a 404. Stable releases are now self-contained and staging is
  retired by `promote.yml` itself.
- **Artifacts are reproducible.** Fixed mtimes in the tar mean the same inputs produce
  the same archive, so a rebuild can be compared against what shipped; a test asserts two
  packages of the same inputs hash identically.
- **`release.yml` verifies before publishing.** It installs the release through the real
  engine (`updaterd install --from`, over a `LocalDir` source) and asserts the binaries land
  executable. If the updater cannot accept a release, nobody can download it.

Two guards exist because both mistakes are easy: `package` refuses a `--version` that
doesn't match `Cargo.toml` (tagging without bumping), and `promote` refuses a version
that doesn't match the staging manifest.

- Channels: `staging` → `stable`. CI publishes candidates to `staging`.
- A canary robot takes a candidate with **one flag, per command**:

  ```
  sudo robotctl update apply daemon --staging
  ```

  An earlier draft said canaries "auto-pull staging", and that was not implementable as written:
  `newest_version` skips anything GitHub flags as a prerelease *and* anything carrying a semver
  prerelease component. That filter is exactly what keeps a customer robot off candidate builds,
  so it stays, and `--staging` is its only opt-in — a second scan under `staging_tag_prefix`
  which allows the *GitHub* flag while still excluding semver prereleases, so a branch build can
  never be mistaken for a candidate. `latest_manifest` is untouched, so `auto_apply` and the
  periodic check keep resolving stable: nothing drifts onto a candidate without a person and
  root.

  The first attempt at this was a board pointed at staging by editing `tag_prefix`, which
  reported `no releases in … with tag prefix "daemon-staging-v"` against a candidate sitting
  right there — the prefix said where to look, and the prerelease filter refused to look.

  **`--staging` refuses when the channel is behind the board.** A release promoted straight to
  stable publishes no candidate — a supported path, and the one `release.yml` labels "NOT
  canaried" — so the staging scan keeps answering with the last version that did publish one.
  On a board already past that version, `--staging` used to install it: verified, swapped, and
  then reverted when a daemon the older release does not contain failed to start. The rollback
  was right and said nothing about the cause, so the resolved candidate is now compared against
  what is installed and the refusal names both versions. `--staging --version X` is unguarded and
  is the way past — an operator naming a candidate is stating intent, which is also how the one
  a board just rolled back from gets reinstalled.
- On green, **promote**: repoint `stable` at the *same bytes* already validated —
  re-sign the `stable` manifest to reference the identical tarball + hash. No
  rebuild, no re-flash, no hand-copying files. Promotion is one command / one
  tap and ships exactly what was tested.
- Bad `stable` → the same move in reverse: repoint `stable` at the prior
  known-good manifest; `min_supported` (§8.1) then pulls robots forward once the
  fix lands.

### 16.4 Provenance

`version.toml` and the update log record each artifact's git SHA + hash, so "the
exact version a client is running" is always reproducible in the lab.

This closes the loop that hurt last time: **humans decide *whether* to promote;
the machine does revert / apply / verify identically every time.**

### 16.5 Bootstrap state — over for the health gate, not for the payload

The `daemon` artifact still ships less than it eventually will: `bin/updaterd`,
`bin/robotctl`, `bin/robotd`, `version.toml`. There is no `mediad` or `btd` yet.

That is not circular: §4.1 establishes that `updaterd` and `btd` ship *inside* the daemon
artifact, so updating the updater with the updater is the real eventual flow — and the
riskiest one. Exercising it first is the point of §9's build order.

Two settings in `updater.example.toml` were deliberately inert until something existed to
gate against. Both are now live:

| | was | now | still pending |
|---|---|---|---|
| `on_apply` | `none` | `restart` with `["robotd", "configd"]` | — |
| `health` | `none` | `socket`, 30s | timeout is a guess until M4 measures a real boot |

`mediad` needed an entry under the old authoritative list and needs none now: the restart
set is derived from the units a release ships, skipping any without an `[Install]`
section, and `mediad.service` has one. So an apply restarts it, and a robot that has
never run it enables it on the next install — the rule is the unit file, not a name
anybody maintains.

**`health = none` was the weakest the design gets**: it commits as soon as the swap
succeeds, so there was no auto-rollback at all, and the boot counter was the only
remaining recovery mechanism. Leaving that state is what M1 was for.

The unit test that pinned the example config to the inert values now asserts the
opposite: `on_apply` must restart `robotd` and must **not** restart `updaterd` or `btd`
(§4.1), and `health` must be a socket probe. A regression to `probe = "none"` would
silently disable auto-rollback while looking like a one-word diff, which is exactly the
kind of change that needs a test standing in front of it.

**What is still untested:** the `systemctl restart` in `on_apply` has never run against
real systemd — there is none on a dev laptop, and stubbing it would test the stub. The
health gate itself *is* tested against a real `robotd` process over a real socket
(`robotd/tests/updater_gate.rs`), so what remains unproven is specifically the restart
step and the 30s timeout. Both land in M4 on the Radxa.

## 17. Open questions / future

- **Config ownership.** Config currently rides with the model bundle. Does any
  config belong to the daemon channel instead, or become its own tiny channel?
  Schema migrations are handled by hooks (§9) regardless.
- **Minimal "did it succeed" phone-home.** Fleet mgmt is deferred, but a single
  success/failure ping per update would let us catch a bad release early and is
  what makes `min_supported` (§8.1) actionable in practice. Worth it?
- Staged rollouts / telemetry / dashboards: explicitly deferred; revisit if
  fleet grows.
- Delta updates: deferred; artifacts are small at current cadence.

Known gaps between this document and the implementation, deliberately open:

- **Competing alternatives within one model slot are not supported.** Each model is a
  component with one version line (§5.5), which covers "walk, jump and stand each
  update independently". It does *not* cover "two different walk models installed, user
  picks one". That needs a `(name, version)` store key, which ripples through ~14 files
  — `Store`'s keyed methods, `known_bad`, `PendingUpdate`, `Pins`, `golden`, `pinned`,
  and the wire types (so an `API_VERSION` bump). It also turns four things per-bundle
  rather than global: prune counts, rollback targets, "latest", and golden. Deferred
  until it's known to be needed; guessing at those four is how the deleted
  `Layout::Library` came about.
- **No way to discover installable models.** The app can list what *is* installed, but
  no `Source` can answer "what could be installed" — adding a model means editing
  config today. Wants a `Source::list_*` operation.
- **No recovery mode.** §8.2's chain is `current → previous → golden`, all three
  implemented including escalation past a missing or known-bad previous. The final
  "minimal recovery mode that can still re-fetch" does not exist.
- **One `RobotClient` serves every component.** A `HealthCheck::Socket { path }` is
  honoured for *which probe to run*, but the socket path itself comes from whatever
  `main` constructed. Fine while both components probe `robotd`; a trap if a
  component ever needs a different peer. Wants a per-component client.

Still open:
- **Phone-delivered artifacts as a fallback** — for a robot with no usable
  internet: never provisioned, captive portal, blocked CDN, offline demo site.
  The engine side is nearly free, because `LocalDir` (§15, §16.1) already applies
  a directory of manifest + artifact + both `.minisig`s through the real
  verification path, and signing makes the delivery transport untrusted by
  construction. The cost is entirely in the link, which must be wifi or USB
  (§3.1). Two shapes, and they solve different problems: the robot hosts an AP
  for the phone to join (needs no robot credentials, but the phone must fetch the
  release over cellular *before* joining, and both mobile OSes resist a network
  with no internet), or — where wifi works but the CDN does not — the phone
  pushes over the LAN, much cheaper but it adds a network-facing ingest listener.
  That listener's blast radius is bounded by signature verification (an unsigned
  upload cannot install; worst case is filling the disk), but it wants a token
  and a deliberate bind regardless (`architecture.md` §2.2). Backup plan, not v1.
- ~~**Manifest staleness reporting**~~ (§8.4.2), **built**: `update.status` carries
  `last_checked`, and `robotctl health` warns when a source has been quiet for a week. Signed
  manifest expiry is still the real defence, deferred until publishing is routine.
- **Config ownership** — does config ride with the model bundle, the daemon, or
  become its own tiny channel? (Hooks handle migrations either way, §9.)
- **Minimal success/failure phone-home** — one ping per update would let us catch
  a bad release early, and is what makes `min_supported` (§8.1) actionable in
  practice. Worth it, or too much for v1?
- **Behaviour/brain layer** — if the higher-level behaviour layer (drives, mood,
  habits) ever ships as its own artifact, it becomes a third channel with its own
  compatibility constraint. Its learned state is also squarely §5.7 material.

Explicitly **not** doing: hardware variant matrix (§5.6), peripheral firmware OTA
(§11.1), staged rollouts / telemetry, delta updates.

Decided since first draft: split hosting (GitHub + HF Hub); `min_supported` floor
in schema; model *bundles with named slots* + `model_api` compatibility; multiple
trusted signing keys; single hardware target; robot-specific state preservation
(§5.7); config in a file rather than the systemd unit.

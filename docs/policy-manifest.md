# The policy manifest, schema 2

What a `manifest.json` beside a microduck `.onnx` says, and what the robot does with each field.
One vocabulary for two shapes: a **single-policy repo** (`<user>/microduck-<name>` on the Hub,
one `policy.onnx`, the fields at the top level) and the **official set**
(`pollen-robotics/microduck-policies`, eleven files, the same fields once per entry under
`policies`). One reader understands both, and asking a publisher for something is "add a field",
never "adopt our format".

`uv run publish` in `pollen-robotics/microduck_rl` writes a conforming single-policy repo from a
checkpoint or an ONNX file. `robotctl policy load <slot> <repo>` and `robotctl policy add <name>
<repo>` read it. `docs/design/policy-channel-design.md` §9 has the reasoning; this file is the
contract.

## The two axes

**`kind` says who ends the policy.**

| `kind` | means | becomes |
| --- | --- | --- |
| `episodic` | runs for `duration_s` and returns itself to a safe pose | a skill, if its command is constant |
| `perpetual` | runs until told otherwise — a gait, or a pose a person has to end | a slot's gait (`policy load`); or, with `unwind_s`, a skill with `--hold` |
| `scripted` | episodic but interruptible: the daemon can change its command mid-flight | recorded; the daemon's own arm reads its timing |

**`entry_pose` says where it starts** — and so the only pose the robot will start it in.

| `entry_pose` | starts from | ends | refused when |
| --- | --- | --- | --- |
| `standing`, or absent | standing, as every skill always has | handed to the gait | the robot is sitting |
| `seated` | the seat `alpha_sitstand` sits in, settled | back in the seat; standing up is still the sit toggle | the robot is standing, rising, or still sitting down |

**Say it.** Absent is standing so that nothing published before the field changes, which means a
seated policy that does not say is installed standing and refused from the seat — the one pose it
works in. The two words are the vocabulary (`sitting` is read as `seated`); anything else,
including a sentence, is a note for a person and is read as absent. `robotctl policy add` prints a
line asking for the word whenever it had to assume.

**`command.encoding` says what the daemon feeds it.**

| `encoding` | the twist | who |
| --- | --- | --- |
| absent or `constant` | a fixed twist for the window, `idle` on the way back | every kick, the roulade, every community one-shot so far |
| `phase` | `[cos 2πφ, sin 2πφ, 0]`, φ from 0 over `period_s` s; episodic hands back at `end_phase`; perpetual wraps | the ground pick; the roller crouch; a community skill added with `policy add` |
| `posture_flag` | one slot carries `sit` or `stand` | the sit↔stand |

A constant-command `episodic` policy is a generic one-shot, and so is a `phase` policy: `policy
add` accepts it and the daemon writes the clock. Episodic duration is `period_s × end_phase`.
Perpetual still needs `--hold`, and φ wraps until then. A `posture_flag` policy is refused by
`policy add` and belongs in the slot the daemon drives (`policy load sitstand …`). The official
set's phase entries are still each mode's ground pick (`policy load ground_pick …`). The daemon
guards this on the encoding, not the name.

**The constant is the default, not the only value.** `policy add --command X,Y,Z` stores the
twist a skill runs on; `robot.do` may carry a `command` of its own — `robotctl robot do <name>
--command X,Y,Z` — which replaces it for that one run. That is how a policy that reads its twist
as *where* is aimed: an object grasp fed `[x, y, 0]`, the object's place on the floor in metres
from the trunk, x ahead and y left. The twist is still constant for the whole window, written
once when the move starts, so nothing about the manifest changes; `idle`, on the way back, is
never replaced. A `phase` or `posture_flag` slot refuses a `command`, since its slots are already
spoken for.

**A skill takes a `command` only inside a range it was given.** `policy add --command-min X,Y,Z
--command-max X,Y,Z` stores, per axis, the least and the most a `robot.do` `command` may be, as
`command_min` and `command_max` in the skill's `[[policy.skill]]` entry. A request outside it on
any axis is refused, naming the axis, the value and the range — refused, not clamped, because an
aim that is 40 cm off is not an aim at the edge of the policy's reach. **Without a range the
skill takes no `command` at all**, only its stored constant: every one-shot published before
this was trained on one twist. So say the trained range in `command.twist` and the README — it
is what whoever adds the skill types, and without it the skill cannot be aimed. For the object grasp that is x 0.05 to 0.15 m, y −0.05 to 0.05 m and a
third value of exactly 0 — trained on x 0.07 to 0.13 and y ±0.03, with the few centimetres beyond
that it tolerates. The manifest carries no range of its own; this is the robot's config.

## Fields

Everything is optional except `file` inside a set. Absent fields are not evidence: a robot refuses
a policy only on a claim that is present and wrong.

| field | type | read by | meaning |
| --- | --- | --- | --- |
| `schema_version` | int | display | `2`. A superset of 1; nothing gates on it |
| `model_api` | int | fetch | daemon API the policy needs; refused if newer than the daemon's |
| `obs_len` | int | fetch | `61`, or `65` for the mouth family; refused if it is neither |
| `action_len` | int | fetch | `14`, or `15` for the mouth family; refused if it is neither — and the pair must be `61`/`14` or `65`/`15` |
| `robot.model` | str | fetch | `microduck`; refused if another robot |
| `robot.hw_rev`, `robot.servos`, `robot.control_hz` | | display | `1`, `xl330`, `50` |
| `name` | str | skills | what a client asks for; defaults to the file's stem |
| `description` | str | display | one line, untrusted — what `policy search` shows under each hit, and `policy fetch` on the way in |
| `kind` | str | skills, slots | see above |
| `duration_s` | float | skills | seconds it runs; for an episodic phase policy `period_s × end_phase` |
| `chain` | bool | skills | a held button starts another run when this one ends |
| `action_scale` | float | skills | its own output scale while it runs |
| `unwind_s` | float | skills, sitstand | seconds driving `command.idle` before handing back; for the sit↔stand, the rise |
| `ramp_s` | float | sitstand | seconds the seat takes to settle; the shutdown sit waits this plus 1 s, then eases into the rest pose |
| `mode` | str | set | `walk` (default) or `roller`; which mode's ground pick a phase entry is |
| `slot` | str | display | for a perpetual gait: the slot it is for (`walk`, `stand`, …), so `policy load <slot> <repo>` is the install line |
| `entry_pose` | str | skills | `standing` (default) or `seated`: the pose it starts from, and the only one the robot starts it in — see above |
| `command.encoding` | str | skills | see above |
| `command.idle` | [3] | skills | the twist that means "stop doing the thing" |
| `command.period_s`, `command.end_phase` | float | skills, ground pick | the phase cycle; a skill needs a positive `period_s`; episodic hands back at `end_phase` |
| `command.sit`, `command.stand`, `command.slot` | | display | the flag's values and where it rides |
| `mouth` | str | fetch | who writes the mouth servo: `robot` (default) or `policy`; refused if `policy` on a 14-action network, or anything else |
| `command.twist`, `command.head`, `command.body`, `command.mouth` | prose | display | what each block means to a person; `mouth` only in the mouth family |
| `training` | object | display | `task_id`, `repo`, `commit`, `branch`, `dirty`, `run`, `checkpoint`, `exported` |
| `eval` | object | display | free-form: what was checked, in what sim, how it did |
| `policies[]` | array | set | one entry per file, with `file` plus any per-policy field above |

**Two families, told apart by shape.** `61`/`14` is every policy published before 2026-12: the
mouth is not in it, and the robot drives the mouth itself. `65`/`15` is the mouth family: the
mouth is a policy joint and its target is the last observation slot — closed (−5°) when nobody
asks, and live in every slot, skills and the ground pick included. **The robot still drives the
mouth servo unless the policy declares otherwise**: `mouth: "policy"` here, and `mouth = "policy"`
in the ONNX metadata, which is the one `robotd` acts on. Without it the network observes the mouth
and its mouth output is discarded ([`robotd-design.md`](design/robotd-design.md) §2.2). `robotd` reads the family off
the network's own input and output widths, so the manifest's pair is a claim it checks, not a
switch it reads; a mixed pair (`65`/`14`, `61`/`15`) is refused at fetch and at load. The layouts
are [`robotd-design.md`](design/robotd-design.md) §2.2's.

`model_api` follows the contract: the mouth family (`65`/`15`) declares **`model_api: 3`**, so a
daemon from before it refuses the policy as "update the daemon first" rather than on a width;
recurrent LSTM exports require `model_api: 2`; legacy feed-forward exports remain API 1. Since
2026-12 the training export also names the observation layout in the ONNX metadata
(`layout = "mouth-v1"`): `robotd` refuses a network whose name is not the one it knows for that
shape, and judges a network without one by its width.
See [recurrent policies](recurrent-policies.md) for the tensor contract, memory lifecycle
and offline rehearsal.

## A single-policy repo

```json
{
  "schema_version": 2,
  "model_api": 1,
  "obs_len": 61,
  "action_len": 14,
  "robot": { "model": "microduck", "hw_rev": 1, "servos": "xl330", "control_hz": 50 },
  "name": "polite-bow",
  "kind": "episodic",
  "duration_s": 4.0,
  "chain": false,
  "entry_pose": "standing",
  "description": "Bows from a two-foot stand and comes back up.",
  "command": { "encoding": "constant", "idle": [0, 0, 0],
               "twist": "unused (zeros)", "head": "unused (zeros)", "body": "unused (zeros)" },
  "training": { "task_id": "Mjlab-PoliteBow-Flat-MicroDuck", "repo": "pollen-robotics/microduck_rl",
                "commit": "0bf9897", "branch": "bow", "dirty": false,
                "run": "pollen-robotics/mjlab_microduck/abc123", "checkpoint": 3000,
                "exported": "2026-09-02T14:05:00Z" }
}
```

The repo carries exactly one `.onnx`, named `policy.onnx`. `robotctl policy add polite-bow
<user>/microduck-polite-bow` reads `duration_s`, `chain`, `action_scale`, `command.idle`,
`unwind_s` and `entry_pose`, refuses on `obs_len`, `action_len`, `model_api`, `robot.model` or a
`posture_flag` encoding, and writes the skill. A phase encoding needs a positive
`command.period_s`; episodic duration is `period_s × end_phase` when the manifest does not declare
`duration_s`. Perpetual still needs `--hold`. `RemiFabre/microduck-flamingo-cycle` is a published
`perpetual` example: no `duration_s`, so `--hold` is required, and its `command.idle` is what the
unwind drives.

## The official set

The same fields, once per entry, under `policies`, plus `file`. The live copy is
`https://huggingface.co/pollen-robotics/microduck-policies/blob/main/manifest.json`; the set's
`phase` entries set each mode's ground-pick timing and its `scripted` entry the sit↔stand's,
which is how a retrained pick with a longer cycle is a tag rather than a daemon release.

Every `file` is a plain file name — no directory, no leading dot. A set whose manifest names one
with a path in it has that entry skipped, by the seeder and by `robotctl policy update` both.

The manifest is installed **into the set**, so `/opt/robot/policies/current/manifest.json` is
what `robotd` reads for the skills. It is also the download list: adding a policy is an entry
here and a tag, and both the first seed of a board and every `policy update` after it take the
list from the revision they are installing.

## The preview clip, which is not a field

A repo may carry a **video of the policy running**, and `robotctl policy search` links it beside
the description. It is a path rather than a manifest field, because that is what publishers were
already doing and what the [policy
playground](https://huggingface.co/spaces/pollen-robotics/microduck-policy-playground) already
reads — asking for a `preview` field would be asking everyone to write down again what the path
already says.

Put it at **`media/preview.mp4`**. That is what most published policies use, and it is the first
thing looked for. The full order, for a repo that has something else:

1. `media/preview.mp4`
2. `preview.mp4`
3. any `.mp4`, `.webm` or `.mov` whose file name starts with `preview`, in any directory
4. any `.mp4`, `.webm` or `.mov` at all
5. any `.gif`

Ties inside a step break on the shallowest path, then the shortest name, then alphabetically, so a
repo with one clip per variant — `10cm/preview.mp4` beside `100cm/preview.mp4` — gets the same
answer on every search rather than whichever the Hub happened to list first.

Step 4 is why a repo whose only video is a screen recording of a viewer shows that: a clip the
publisher chose to ship beats no clip, and nothing here can tell what is in one. A repo that would
rather show nothing should carry no video, or keep it out of the Hub repo.

The search reads it from the file list the Hub already returns, so a preview costs no extra
request. The description does cost one `manifest.json` GET per repo that has one — bounded, and
dropped rather than waited on past a few seconds, because a list of policies is worth less late
than it is plain.

## Changes from schema 1

Schema 1 was the official set's first shape: `kind` with the values `perpetual`, `episodic`,
`scripted`, where `scripted` meant "the daemon generates the command" and was applied to the
ground pick. Schema 2 moves that meaning to `command.encoding`, makes `scripted` mean
interruptible-episodic (the sit↔stand), and adds `chain`, `ramp_s`, `mode`, `entry_pose`,
`training`, `eval`, and the `command.*` timing fields. A daemon reading a schema-1 file gets the
prototype's timing for everything and the same three skills; nothing is refused on the version.

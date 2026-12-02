# Stage 8 — A real robot

Hardware punishes carelessness: gears break, batteries sag, and a policy that walked in sim may
not walk here. Go slowly.

## 8.1 Before you power it

- Read [`docs/robot/cheatsheet.md`](../docs/robot/cheatsheet.md) end to end.
- Know your **stop**: on the gamepad and with `robotctl`. Stop means *stand still*, not go limp.
- Have the duck on a stand, or held, for the first enable of any new policy.
- Charged battery. Low voltage weakens every servo and changes how a policy behaves.

## 8.2 Drive the stock duck

[Pair a gamepad](../docs/robot/pair-a-gamepad.md), then drive. Or, without network or ssh, use
[`duckctl`](../docs/robot/duckctl.md) from a laptop over Bluetooth. Watch `robotctl monitor` while
it walks. Seeing real joint velocities and IMU data next to what you saw in sim is educational.

## 8.3 A development board

[`docs/robot/install-dev.md`](../docs/robot/install-dev.md) takes a board from blank to taking
branch builds. Then [`docs/robot/cheatsheet-dev.md`](../docs/robot/cheatsheet-dev.md) has the
commands that need a dev board.

## 8.4 Push your own build

```bash
scripts/dev-push.sh <user@board>          # cross-compiles here, installs there, ~1 minute
```

It installs as an ordinary **gated update**: if your build comes up unhealthy, `updaterd` rolls it
back on its own. See [`docs/robot/dev-push.md`](../docs/robot/dev-push.md), and
[`docs/design/updater-design.md`](../docs/design/updater-design.md) for how the gate works.

Remember from [`AGENTS.md`](../AGENTS.md): a dev build is superseded by the next `daemon-dev-main`
build the board's six-hourly check finds.

## 8.5 Put your policy on it

Policy files come from paths in the params file, so you can drop your `.onnx` on the board and
point a slot at it without cutting a release (`robotctl policy …`; see the cheat sheet and
[`docs/design/policy-channel-design.md`](../docs/design/policy-channel-design.md)). First enable on
a stand. Then on the floor at low speed.

If it walks in sim but not on hardware, suspect in this order: battery voltage; the servo
variant mix (metal or plastic gears) differing from training; missing command-delay or backlash
randomisation in training; joint calibration or offsets.

## Checkpoint

- [ ] Drove the stock duck with a pad and with `duckctl`
- [ ] `dev-push.sh` installed your branch; you watched `robotctl health` report it healthy
- [ ] Your own policy walked on the floor

Next: [Stage 9 — Make it yours](09-make-it-yours.md)

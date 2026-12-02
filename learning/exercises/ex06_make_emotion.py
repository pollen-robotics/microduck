"""Exercise 6 — Create your own emotion (a new action with no training).

Stage: 10-adding-new-actions

An emotion is two files with the same name (see `robotd/src/emotion.rs`):

    <name>.json   keyframes: head, body pose and beak over time
    <name>.wav    a sound that starts with it (optional; played with `aplay`)

While it plays, the keyframes replace the head command, the body pose and the mouth;
the walking/standing policy still balances the robot underneath, and safety still
applies. So an emotion cannot move the legs directly. It moves them only through the
body pose (lean/crouch), which the policy turns into leg motion.

This script writes `wiggle.json` + `wiggle.wav` into ./my_emotions/.

Run:  python3 ex06_make_emotion.py
Then: try it in the simulator or on a robot (see 10-adding-new-actions.md, path A).
"""

import json
import math
import struct
import wave
from pathlib import Path

NAME = "wiggle"
DURATION_S = 2.4
STEP_S = 0.1           # keyframe spacing; robotd interpolates between keyframes

# Safe ranges. Body pose limits come from duck-ipc-proto (`robot.pose`): the policy was
# trained on z -0.025..+0.010 m and roll/pitch +-0.26 rad. Outside those it is leaning on
# inputs it never saw. Head angles are radians; head_pitch > 0 is beak down.
BODY_Z = (-0.025, 0.010)
BODY_PITCH = (-0.26, 0.26)


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def keyframe(t):
    """What the duck does at time t (seconds). Edit this function to design your own."""
    phase = t / DURATION_S                       # 0 -> 1 over the emotion
    envelope = math.sin(math.pi * phase)         # ease in and out: starts and ends at rest
    return {
        "t": round(t, 3),
        "neck": 0.0,
        "head_pitch": round(0.15 * envelope, 4),                              # slight bow
        "head_yaw": round(0.5 * envelope * math.sin(2 * math.pi * 3 * phase), 4),   # look left/right 3x
        "head_roll": round(0.25 * envelope * math.sin(2 * math.pi * 6 * phase), 4), # tilt 6x
        "body_pitch": round(clamp(0.08 * envelope, *BODY_PITCH), 4),          # lean forward a bit
        "body_z": round(clamp(-0.015 * envelope, *BODY_Z), 4),                # crouch a bit
        "mouth": round(0.8 if (int(t / 0.3) % 2 == 0 and 0.2 < phase < 0.8) else 0.0, 3),  # beak flaps
        "skill": None,           # "sit" here would sit the robot down at this keyframe
    }


def write_keyframes(path):
    n = int(round(DURATION_S / STEP_S))
    frames = [keyframe(i * STEP_S) for i in range(n + 1)]
    path.write_text(json.dumps({"keyframes": frames}, indent=1))
    return frames


def write_sound(path, seconds=DURATION_S, rate=22050):
    """A rising-and-falling chirp. Any normal PCM .wav works; this one is 16-bit mono."""
    with wave.open(str(path), "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(rate)
        frames = bytearray()
        for i in range(int(seconds * rate)):
            t = i / rate
            freq = 600 + 400 * math.sin(2 * math.pi * 1.25 * t)
            amp = 0.3 * math.sin(math.pi * t / seconds)
            sample = amp * math.sin(2 * math.pi * freq * t)
            frames += struct.pack("<h", int(sample * 32767))
        w.writeframes(bytes(frames))


def check(frames):
    """The same rules robotd applies, plus the safe ranges above."""
    times = [f["t"] for f in frames]
    assert times == sorted(times), "keyframe times must increase"
    for f in frames:
        assert BODY_Z[0] <= f["body_z"] <= BODY_Z[1], f
        assert BODY_PITCH[0] <= f["body_pitch"] <= BODY_PITCH[1], f
        assert 0.0 <= f["mouth"] <= 1.0, f
    print(f"{len(frames)} keyframes over {times[-1]} s — ranges OK")


def main():
    out = Path("my_emotions")
    out.mkdir(exist_ok=True)
    frames = write_keyframes(out / f"{NAME}.json")
    write_sound(out / f"{NAME}.wav")
    check(frames)
    print(f"wrote {out / NAME}.json and {out / NAME}.wav")
    print()
    print("Simulator: copy both into robotd/emotions/, restart scripts/duck-sim,")
    print(f"           then: scripts/duck-sim ctl robot do {NAME}")
    print("Robot:     sudo cp them to /var/lib/robot/emotions/, sudo systemctl restart robotd,")
    print(f"           then: robotctl robot do {NAME}   and   sudo robotctl pad bind x {NAME}")

    # --- Your turn -------------------------------------------------------
    # 1. Design a "shy" emotion: head turns away and down, body crouches, slow.
    # 2. Add "skill": "sit" on the last keyframe of a "tired" emotion.
    # 3. Open robotd/emotions/laugh.json and plot head_pitch over time. How was it shaped?
    # 4. Record your own voice as a .wav and use it instead of the chirp.


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Regenerate robotd/emotions/ from a clone of microduck_emotions.

    git clone https://github.com/pollen-robotics/microduck_emotions /tmp/microduck_emotions
    python3 scripts/vendor-emotions.py /tmp/microduck_emotions robotd/emotions

Writes one <name>.json and <name>.wav per emotion, cut to what the real duck plays: the keyframes
inside the sound's window, re-timed to start at 0, the beak on the sound (`mouth_from_wav`), and the
voice its wav was made in (`voice_seed`), so every duck sings it again in its own. The set ships inside every daemon release and robotd loads
it from there (robotd/src/emotion.rs), so this is how a new or changed emotion reaches the robots:
rerun, commit, release.
"""

import array
import json
import math
import pathlib
import shutil
import sys
import wave

# The voice the emotions were designed in: the first duck's, Personality(4145077059) in the emotions
# repo's quack.py and the bank `sounds render-all --seed 4145077059` renders.
VOICE_SEED = 4145077059

MOUTH_STEP_S = 0.02


def mouth_from_wav(path):
    """Beak opening 0..1 every MOUTH_STEP_S: the sound's loudness, lightly smoothed.

    The emotions repo's own recipe without its 0.16 s lag. That lag stood in for the servo in the
    simulation; on a duck the real servo is late by itself, and the beak moved well after the sound.
    """
    with wave.open(str(path)) as w:
        assert (w.getnchannels(), w.getsampwidth()) == (1, 2), f"{path}: not 16-bit mono"
        x = array.array("h", w.readframes(w.getnframes()))
        win = int(w.getframerate() * MOUTH_STEP_S)
    rms = [math.sqrt(sum(v * v for v in x[i : i + win]) / win) for i in range(0, len(x) - win + 1, win)]
    padded = [0.0, *rms, 0.0]
    smooth = [sum(padded[i : i + 3]) / 3 for i in range(len(rms))]
    full = 0.6 * max(smooth)
    return [min(v / full, 1.0) for v in smooth]


src = pathlib.Path(sys.argv[1]).expanduser()
out = pathlib.Path(sys.argv[2]).expanduser()
out.mkdir(parents=True, exist_ok=True)
for e in json.loads((src / "emotions.json").read_text())["emotions"]:
    if e["name"] == "play_dead":
        continue  # its dead pose needs a joint-level call the runtime does not have yet
    start, end = e["sound_at_s"], e["sound_at_s"] + e["duration_s"]
    keys = [
        dict(k, t=round(k["t"] - start, 3))
        for k in json.loads((src / e["keyframes"]).read_text())["keyframes"]
        if start - 1e-6 <= k["t"] <= end + 1e-6
    ]
    mouth = mouth_from_wav(src / e["sounds"][0])
    for k in keys:
        i = round(k["t"] / MOUTH_STEP_S)
        k["mouth"] = round(mouth[i], 3) if i < len(mouth) else 0.0
        if e["name"] == "angry" and 0.3 <= k["t"] <= 0.6:
            k["mouth"] = 1.0  # held wide on the first bark, so a leash in the beak drops
    if e["name"] == "curious":  # the real duck keeps only the two tilts
        for k in keys:
            k["neck"] = k["head_pitch"] = 0.0
    (out / f"{e['name']}.json").write_text(json.dumps({"voice_seed": VOICE_SEED, "keyframes": keys}))
    shutil.copy(src / e["sounds"][0], out / f"{e['name']}.wav")

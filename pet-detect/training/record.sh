#!/usr/bin/env bash
# Record training clips from a duck's head mic onto this machine.
#
#   training/record.sh normal autonomous     record until Ctrl-C: <label> <name>
#   training/record.sh petting scratch 30    one take: <label> <name> <seconds>
#   training/record.sh                       guided session: every take in TAKES, in order
#
# Until Ctrl-C is the way to collect a lot: let the duck run in autonomous mode for a while as
# `normal`, then run it again as `petting` while you pet it the whole time. It is saved in
# CHUNK_S pieces (default 30 s), so a dropped connection or Ctrl-C loses at most the piece in
# progress. Only robotd's petting worker opens the mic, and while autonomous it does: set
# `audio.pet_detect = false` (sudo robotctl configure) for the session, and unset it after.
#
# Clips land in pet-detect/data/<label>/<name>-<time>.wav, which is what train.py reads
# (`petting` and `normal`). They are not committed. The duck is DUCK (default
# microduck@192.168.1.22); its mic is ALSA `default`, the face board's PDM mic on a beta or
# later board. Nothing else may hold the mic while recording (see above).
set -euo pipefail

DUCK=${DUCK:-microduck@192.168.1.22}
DEVICE=${DEVICE:-default}
DATA="$(cd "$(dirname "$0")/.." && pwd)/data"

# label | name | seconds | what to do
TAKES=(
  "normal|quiet|30|Leave the duck standing in a quiet room. Don't touch it."
  "normal|room|45|Talk near it, move around, put on music or the TV. Don't touch it."
  "normal|walking|60|Let it walk (autonomous mode or the app). Don't touch it."
  "normal|voice|30|Make it quack/coo/sing (robotctl, the app). Don't touch it."
  "normal|handling|45|Pick it up, carry it, set it down, hold its body. Not its head."
  "normal|bumps|30|Tap the table, knock its shell and feet, let it bump into things."
  "petting|scratch|45|Scratch the top of its head with a fingertip, varying speed."
  "petting|stroke|45|Stroke its head front to back with flat fingers, slow and fast."
  "petting|nails|30|Scratch the head lightly with nails."
  "petting|sides|30|Rub the cheeks and the back of the head."
  "petting|standing|45|Pet it any way you like while it stands, with the room as it is."
  "petting|walking|30|Pet it while it walks or moves its head, if you can."
)

record() {
  local label=$1 name=$2 secs=$3
  mkdir -p "$DATA/$label"
  local out="$DATA/$label/$name-$(date +%Y%m%d-%H%M%S).wav"
  echo "  recording ${secs}s → ${out#"$DATA"/}"
  # With -d, arecord knows the length and writes a complete WAV header to stdout.
  ssh -n -o BatchMode=yes "$DUCK" \
    "arecord -q -D $DEVICE -f S16_LE -r 16000 -c 1 -d $secs -t wav -" >"$out.part" || {
    rm -f "$out.part"
    echo "  arecord failed: is robotd's petting worker holding the mic? Set audio.pet_detect = false."
    exit 1
  }
  mv "$out.part" "$out"
}

if [[ $# -ge 3 ]]; then
  record "$1" "$2" "$3"
  exit 0
fi

if [[ $# -eq 2 ]]; then
  chunk=${CHUNK_S:-30}
  trap 'rm -f "$DATA/$1"/*.part; echo; echo "stopped: $(ls "$DATA/$1" | grep -c "^$2-.*\.wav$") $1/$2 pieces of ${chunk}s"; exit 0' INT
  echo "Recording $1/$2 in ${chunk}s pieces. Ctrl-C to stop."
  while true; do record "$1" "$2" "$chunk"; done
fi

ssh -o BatchMode=yes -o ConnectTimeout=5 "$DUCK" true \
  || { echo "can't reach $DUCK (set DUCK=user@host)"; exit 1; }
echo "Guided session: ${#TAKES[@]} takes. Enter to record, s to skip, q to stop."
for take in "${TAKES[@]}"; do
  IFS='|' read -r label name secs what <<<"$take"
  echo
  echo "[$label/$name, ${secs}s] $what"
  read -r -p "  ready? " ans </dev/tty
  case $ans in
    q) break ;;
    s) continue ;;
  esac
  record "$label" "$name" "$secs"
done
echo
echo "Done. Clips per label:"
for d in "$DATA"/*/; do echo "  $(basename "$d"): $(ls "$d" | grep -c '\.wav$')"; done

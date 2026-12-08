#!/bin/sh
# Install Navette's floor model, downloading it from the Hugging Face Hub.
#
# `mediad` reads it from /opt/robot/detector/floor/current (`robotd_params::FloorSegParams::dir`)
# and runs it for `navd` whenever `navd` subscribes, and for the console's overlay while
# `[floor_seg] enabled` is on. Without this a fresh robot has no floor and `navd` cannot drive.
# It is `seed-detector.sh` for a different model: read that script (and `seed-policies.sh` before
# it) for the reasoning behind every rule here, which is the same.
#
# Run by `hooks/postinstall` on every update and so by `scripts/install.sh` on a fresh board.
#
# THE RULE THAT MATTERS: never touch a set this script did not install. `current` pointing at
# anything but a `seed-*` directory means something else put a model there — a hand copy from
# `docs/project/floor-seg-npu.md`, a retrain being tried — and replacing it would silently undo
# that on the next unrelated daemon update.
#
# Never fatal: a robot without the model has no floor, `mediad` says so to whoever subscribes,
# and the next update tries again.
#
# **The Hub's names are not the robot's.** `pollen-robotics/floor_seg` publishes `floor.onnx` and
# its fp16 DVT build `floor_rk3566_fp16.rknn`; `mediad` looks for `floor_seg.rknn` then
# `floor_seg.onnx`. Each pair below is `<hub name>:<installed name>`.
#
# Usage: seed-floor.sh [DETECTOR_ROOT]
# Defaults to what a robot uses; the argument exists so this can be tested off a board.
set -eu

TOP="${1:-/opt/robot/detector}"
FLOOR_ROOT="${TOP}/floor"

# The pin: a commit of the model repo, which carries no tags. An xtask test asserts these literals
# match `[workspace.metadata.floor_seg]` in Cargo.toml — this script runs from inside a release and
# cannot read the manifest. A floor, not a ceiling: what a board installs when it has *nothing*.
FLOOR_REPO="${FLOOR_REPO:-pollen-robotics/floor_seg}"
FLOOR_VERSION="${FLOOR_VERSION:-f8f2695d214cb3a25e8c2729d4010a23a60f729a}"
FLOOR_BASE_URL="${FLOOR_BASE_URL:-https://huggingface.co/${FLOOR_REPO}/resolve/${FLOOR_VERSION}}"

# NPU first, then the CPU fallback for a board whose NPU is off — `FloorSegParams::models_for`.
FLOOR_FILES="floor_rk3566_fp16.rknn:floor_seg.rknn floor.onnx:floor_seg.onnx"

# 3 MB and 4 MB: twenty seconds each keeps the hook inside its 120-second budget beside the
# policies' and the detector's seeders.
CURL_OPTS="--fail --location --silent --show-error --connect-timeout 5 --max-time 20"

short="$(printf '%s' "$FLOOR_VERSION" | cut -c1-7)"
target="releases/seed-${short}"

write_source() {
    [ ! -f "$1/.source" ] || return 0
    {
        echo "repo=${FLOOR_REPO}"
        echo "version=${2}"
        echo "fetched=$(date -u +%Y-%m-%dT%H:%M:%SZ)"
    } > "$1/.source" || echo "seed-floor: cannot record where this model came from" >&2
}

live="$(readlink "${FLOOR_ROOT}/current" 2>/dev/null || true)"

# A set that is already installed is never replaced — whoever installed it.
if [ -n "$live" ]; then
    case "$live" in
        releases/seed-*) ;;
        *) echo "seed-floor: ${FLOOR_ROOT}/current is not ours; leaving it alone" >&2 ;;
    esac
    exit 0
fi
# A hand copy into a plain `current/` directory, as the doc used to say: someone's, left alone.
if [ -d "${FLOOR_ROOT}/current" ]; then
    echo "seed-floor: ${FLOOR_ROOT}/current is a directory someone put there; leaving it alone" >&2
    exit 0
fi

staging="${FLOOR_ROOT}/releases/.staging"
rm -rf "$staging"
mkdir -p "$staging" || { echo "seed-floor: cannot create ${staging}" >&2; exit 0; }

# Everything into staging first, so a partial download is never what `current` points at.
ok=yes
for pair in $FLOOR_FILES; do
    hub="${pair%%:*}"
    name="${pair#*:}"
    # shellcheck disable=SC2086  # CURL_OPTS is a deliberate word list
    if ! curl $CURL_OPTS -o "${staging}/${name}" "${FLOOR_BASE_URL}/${hub}"; then
        echo "seed-floor: could not fetch ${hub} from ${FLOOR_BASE_URL}" >&2
        ok=no
        break
    fi
done

if [ "$ok" = no ]; then
    rm -rf "$staging"
    echo "seed-floor: leaving the board without a floor model for now" >&2
    exit 0
fi

chmod 644 "$staging"/floor_seg.* 2>/dev/null || true
write_source "$staging" "${FLOOR_VERSION}"

rm -rf "${FLOOR_ROOT:?}/${target}"
mv "$staging" "${FLOOR_ROOT}/${target}" \
    || { echo "seed-floor: cannot install into ${target}" >&2; exit 0; }

# `current -> releases/<something>`, relative, swapped rather than rewritten.
ln -sfn "$target" "${FLOOR_ROOT}/current.new" || {
    echo "seed-floor: cannot stage ${FLOOR_ROOT}/current" >&2
    exit 0
}
if ! mv -T "${FLOOR_ROOT}/current.new" "${FLOOR_ROOT}/current" 2>/dev/null; then
    if ! { rm -f "${FLOOR_ROOT}/current" \
        && mv "${FLOOR_ROOT}/current.new" "${FLOOR_ROOT}/current"; }; then
        echo "seed-floor: cannot point ${FLOOR_ROOT}/current at ${target}" >&2
        exit 0
    fi
fi
echo "seed-floor: installed ${FLOOR_REPO}@${short}" >&2

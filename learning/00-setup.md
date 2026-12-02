# Stage 0 — Set up your machine

Goal: by the end of today this repo builds, its tests pass, and the exercises run.

## 1. Rust

The workspace needs **Rust 1.89 or newer** ([`CONTRIBUTING.md`](../CONTRIBUTING.md)), and must
not need anything newer than **1.94.1**, which is what the robot's Yocto image builds with. A
distro `apt install cargo` is usually far older (Ubuntu 22.04 ships 1.75), so install through
`rustup`:

```bash
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh   # then open a new shell
rustup default stable
rustc --version                       # must say 1.89 or newer
```

If `which cargo` still says `/usr/bin/cargo`, the old distro one is first on your `PATH`.
Remove it (`sudo apt remove cargo rustc`) or put `~/.cargo/bin` first.

On Linux, some crates bind C libraries:

```bash
sudo apt-get install -y libudev-dev libgstreamer1.0-dev \
  libgstreamer-plugins-base1.0-dev libgstreamer-plugins-bad1.0-dev
```

Now prove the checkout is sound:

```bash
cargo test -p duck-control            # the control library: fast, no hardware
cargo test --workspace                # everything; takes a while the first time
```

No hardware, no network and no Docker are needed for the tests.

## 2. Python, for the exercises

```bash
cd learning/exercises
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
python ex01_gravity.py
```

## 3. Python, for training (Stage 5; can wait)

`microduck_rl` uses **Python 3.12** and **uv**, and training needs an **NVIDIA GPU with CUDA**
because it runs on MuJoCo Warp. With no GPU you can still do everything else, and its `--hf-jobs`
flag runs training on Hugging Face's machines.

```bash
curl -LsSf https://astral.sh/uv/install.sh | sh
cd ..                                  # beside this repo, so duck-sim finds it
git clone https://github.com/pollen-robotics/microduck_rl
cd microduck_rl
uv run list-envs                       # first run creates the environment
```

Putting `microduck_rl` **beside** `microduck` matters: `scripts/duck-sim` looks there (or
wherever `DUCK_SIM_RL` points) for the simulator body and for `libonnxruntime`.

## 4. An editor

VS Code with **rust-analyzer** (Rust) and **Python** (Pylance) is the easy choice. Jumping with
"Go to definition" is how you will read this codebase in Stage 6, so make sure it works: open
`robotd/src/control.rs`, Ctrl-click `Observation::build`, and you should land in
`duck-control/src/obs.rs`.

## Checkpoint

- [ ] `rustc --version` ≥ 1.89
- [ ] `cargo test -p duck-control` is green
- [ ] `python ex01_gravity.py` prints a table
- [ ] Go to definition works across crates

Next: [Stage 1 — Foundations](01-foundations.md)

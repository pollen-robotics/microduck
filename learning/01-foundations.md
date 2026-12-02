# Stage 1 — Foundations

You need five things before the rest makes sense. You do **not** need to master them; you need
enough to read the code and not be stopped. For each one: what you need, why the duck needs it,
and where to learn it.

## 1.1 Maths

| Topic | Why the duck needs it | Enough to know |
|---|---|---|
| Vectors and matrices | observations are vectors; a neural net is matrix multiplies | dot product, matrix × vector, transpose |
| Coordinate frames | gyro, gravity and commands are all "in the trunk frame" | world frame vs body frame, and changing between them |
| Rotations: angles, matrices, **quaternions** | the IMU reports orientation as a quaternion | rotate a vector by a quaternion; why yaw does not change gravity |
| Derivatives, gradient | training is gradient descent; velocity is the derivative of position | chain rule; gradient = steepest uphill |
| Probability | the policy is a Gaussian; RL is about expected return | mean, variance, normal distribution, expectation, log-probability |

**Learn from:** 3Blue1Brown's *Essence of Linear Algebra* and *Essence of Calculus* (YouTube), then
the 3Blue1Brown/Ben Eater interactive quaternion videos. Khan Academy for probability.

**Do:** [`exercises/ex01_gravity.py`](exercises/ex01_gravity.py). It is the exact maths in
`duck-control/src/imu.rs`.

## 1.2 Physics, a little

Newton's second law for rotation (torque = inertia × angular acceleration), friction, and what
a **centre of mass** and a **support polygon** are. That is why a biped falls, and why the home
pose in `duck-control/src/model.rs` has a comment about moving the trunk 5 mm forward to put the
centre of mass over the ankle.

**Learn from:** any intro mechanics course (Khan Academy "Physics: rotational motion"). For
robots specifically: Kevin Lynch's *Modern Robotics*, chapters 2–4 (free videos and PDF), when
you want depth.

## 1.3 Python + NumPy + PyTorch

Training is Python. You need: functions and classes, NumPy arrays and broadcasting, and in PyTorch
`nn.Module`, `optimizer.step()` and autograd.

**Learn from:** the official Python tutorial; *NumPy: the absolute basics for beginners*;
PyTorch's *Learn the Basics* tutorial (an afternoon). Andrej Karpathy's *Neural Networks: Zero to
Hero* (the micrograd video) gives the best intuition for backprop.

**Do:** read [`exercises/ex04_onnx_policy.py`](exercises/ex04_onnx_policy.py) and make sure each
line makes sense.

## 1.4 Rust

The robot side is entirely Rust. Priorities, in order:

1. Ownership, borrowing, `&` vs `&mut`. **Essential:** `safety.rs` uses the borrow checker so that
   only one thing can ever write to the motors.
2. `struct`, `enum`, `match`, `Option`, `Result`, and the `?` operator.
3. Traits and generics, e.g. `trait RobotIo` and `Safety<T: RobotIo>`. That is how the same loop
   drives real servos, a fake, or a simulator.
4. Fixed-size arrays and const generics (`[f32; 61]`, `fill<const N: usize>`): the observation
   code leans on them for compile-time safety.
5. Modules, crates, workspaces, and `cargo test`.
6. *Later:* threads and channels, `tokio` async, serde/JSON. These are the daemon side.

**Learn from:** *The Rust Programming Language* ("the book"), chapters 1–10 and 13, then
*Rustlings* exercises. *Rust by Example* for quick lookups.

**Do:** in `duck-control`, read `src/io.rs` (the `RobotIo` trait and `FakeIo`), then run
`cargo test -p duck-control io` and read the tests. Write one new test.

## 1.5 Linux and git

The robot is an aarch64 Linux board. You will use: a shell, ssh, `systemctl` / `journalctl`
(every daemon is a systemd service), file permissions, Unix sockets, and git branches.

**Learn from:** *The Missing Semester of Your CS Education* (MIT, free), lectures 1–6.

## Checkpoint

- [ ] Explain what a quaternion is for, and why `[0, 0, -1]` means "upright"
- [ ] In Python: train a 2-layer MLP on any toy dataset with PyTorch
- [ ] In Rust: write a trait with two implementations and a generic function using it, plus tests
- [ ] ssh into a machine, read a systemd unit's log with `journalctl -u <unit>`

Next: [Stage 2 — Meet the robot](02-the-robot.md)

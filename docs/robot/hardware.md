# Hardware

What is inside a microduck, for somebody writing software against one. This page owns the parts
list. What a part *does* in software belongs to the page that owns that mechanism, and this page
links to it rather than saying it again. That matters most for the numbers the code sets, like
the LED thresholds and the servo IDs: the link is the authority, not a copy here.

It describes the production robot: Seeed's RK3566 main board with the V1.0 face board,
`face-board-v1` in `robotd.toml`. The two boards before it, `zero3` and `beta`, are in
[`robotd-params/src/board.rs`](../../robotd-params/src/board.rs), which says what each one carries.

## Compute

| | |
|---|---|
| SoC | Rockchip RK3566: 4 × Cortex-A55 (`aarch64`), Mali-G52 GPU, 0.8 TOPS NPU, a VPU that encodes H.264 |
| RAM | 1 GB LPDDR4X |
| Storage | 64 GB eMMC |
| Radio | Wifi and Bluetooth (BLE for the app, Classic for the gamepad) on one antenna |

The NPU runs the duck detector: [`project/npu-bringup.md`](../project/npu-bringup.md).

## Sensors

| Part | Where | Notes |
|---|---|---|
| Camera: GalaxyCore GC2093 | Front of the head | 1920×1080 at 30 fps, the sensor's only mode. Streamed at 1280×720, same field. |
| Camera lens | | M12 × P0.5, F2.0, 2.9 mm. Field of view 116° horizontal, 60° vertical, 142° diagonal, through strong barrel distortion. |
| ToF: ST VL53L8CX | Front of the head | 8×8 zones over 45° × 45°, about 4 m. |
| IMU: ST LSM6DSV16X | Head, on the face board | Fuses its own orientation. `[head_imu]` in `robotd.toml`. |
| IMU: ST LSM6DSV16X | Trunk, on the `imu_to_dxl` board | On the servo bus, read in the control loop's tick. |
| NFC reader: ST ST25R100 | Head | Two antennas, each under a zone marked NFC: the top of the head, for tags, and the beak, for accessories like the e-ink display. |
| Microphone | Front of the head, below the ToF | Mono. |

The camera calibration is a solve of one unit that every robot shares,
[`CameraIntrinsics::beta`](../../robotd-params/src/lib.rs). Its focal length alone reads as an
85° field, because that is the field a lens with no distortion would have. The real lens covers
116°, and the distortion coefficients are what account for the difference. A consumer that
undistorts the frame before measuring angles gets the right answer. One that takes the focal
length at face value is wrong near the edges, and most wrong in the outer columns.

The sensor frames, and how the head's pose moves them, are
[`design/robotd-design.md`](../design/robotd-design.md).

## Servos

Fifteen Robotis XL330-M288-T on one half-duplex UART, with the trunk IMU board as a sixteenth
device. Firmware v46 or newer. The bus, the IDs and what a swapped-in servo goes through are
[`design/robotd-design.md`](../design/robotd-design.md). The ID of each joint is
[`JOINT_IDS`](../../duck-ipc-proto/src/lib.rs), and it is printed on the servo:

| | Hip yaw | Hip roll | Hip pitch | Knee | Ankle |
|---|---|---|---|---|---|
| Right leg | 10 | 11 | 12 | 13 | 14 |
| Left leg | 20 | 21 | 22 | 23 | 24 |

| Neck pitch | Head pitch | Head yaw | Head roll | Mouth |
|---|---|---|---|---|
| 30 | 31 | 32 | 33 | 34 |

## Audio

A mono speaker, 2 W into 4 Ω, in the head, on the main board's RK809 codec. Volume is `[audio]`
in `robotd.toml`.

## Lights and button

On the head, all owned by daemons and described in
[`design/architecture.md` §3.2](../design/architecture.md): the RGB flashlight and the red camera
LED on the front; the status LED (green and red) and the network LED (green and blue) on the right
side; the three-step battery gauge on the left side.

The **face button** sits behind a hole on the front of the head and takes a pin. Held for 5 s, it
opens ssh on wifi for 30 minutes, with a honk. That is
[`configd/src/wifi_ssh.rs`](../../configd/src/wifi_ssh.rs). It does not pair a gamepad: a tag
does, or `robotctl pad pair` ([`pair-a-gamepad.md`](pair-a-gamepad.md)).

On the body: the power button, a white power LED, and the charge LED.

## Power

| | |
|---|---|
| Battery | Sony NP-F550 form factor, 2S Li-ion. It feeds the servos directly, with no regulator. |
| Charging | USB-C on the body, 5 V ⎓ 2 A. The battery charges in the robot. |
| Gauge | Linear from the bus voltage, 6.6 V empty to 8.2 V full under load: [`battery_percent`](../../duck-control/src/model.rs). |

The charge LED is one red and green LED (both on looks orange) driven by the charger chip. No
software reads or writes it:

| Charger | Red | Green |
|---|---|---|
| Charging | On | Off |
| Charged | Off | On |
| Input overvoltage, battery short circuit | Blinking 1 Hz | Off |
| Charger connected, no battery | Blinking 1–4 Hz | On |
| Anything else | Off | Off |

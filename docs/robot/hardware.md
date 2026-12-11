# Hardware

What a microduck is made of, part by part. This page owns the hardware: what is in the robot,
where it is, and the figures that come from the parts rather than from the software. What a part
*does* in software belongs to the page that owns that mechanism, and this page links to it rather
than saying it again. That matters most for the numbers the code sets, like the LED thresholds,
the servo IDs and the camera calibration: the link is the authority, not a copy here.

It describes the production robot: Seeed's RK3566 main board with the V1.0 face board,
`face-board-v1` in `robotd.toml`. The two boards before it, `zero3` and `beta`, are in
[`robotd-params/src/board.rs`](../../robotd-params/src/board.rs), which says what each one carries.

## At a glance

| | |
|---|---|
| Size | 25 cm tall, 14 cm wide |
| Weight | 825 g |
| Degrees of freedom | 15: 5 per leg, 4 in the neck and head, 1 in the beak |
| Computer | Rockchip RK3566, 1 GB RAM, 64 GB eMMC |
| Senses | Camera, ToF depth sensor, 2 IMUs, NFC reader with 2 antennas, microphone |
| Battery | NP-F550, removable, up to 3 h depending on use |
| Radio | Wifi and Bluetooth |
| Colourways | Cream, Graphite, Lavender, Sky |

Plastic shells over a frame of servos, steel ball bearings in the joints, and soft parts on the
beak, around the eye and under the feet.

## Where things are

| | |
|---|---|
| **Head** | The main board (RK3566, memory, storage) under a heatsink and a small fan. The face board behind the face: camera, ToF, microphone, flashlight, camera LED, the face button. The speaker. The head IMU. Both NFC antennas. The SYSTEM, RADIO and battery lights on the sides. The neck and head servos, and the beak's. |
| **Body** | The power board: battery, charging, and power to the servos. The trunk IMU. The battery bay underneath, between the legs, with a wire holder that locks the battery in. The power button and the PWR and CHG lights on top, the USB-C port on the back. |
| **Legs** | Five servos each. Soft soles, and feet that take the Accessory pack's roller skates. |

## Compute

| | |
|---|---|
| SoC | Rockchip RK3566: 4 × Cortex-A55 (`aarch64`), Mali-G52 GPU, 0.8 TOPS NPU, a VPU that encodes H.264 |
| RAM | 1 GB LPDDR4X |
| Storage | 64 GB eMMC |
| Cooling | Heatsink and fan, in the head |
| Radio | Wifi and Bluetooth, on one antenna |

The NPU runs the duck detector: [`project/npu-bringup.md`](../project/npu-bringup.md).

## Sensors

| Part | Where | Notes |
|---|---|---|
| Camera: GalaxyCore GC2093 | Front of the head | 1920×1080 at 30 fps, the sensor's only mode. Streamed at 1280×720, same field. |
| Camera lens | | M12 × P0.5, F2.0, 2.9 mm. Field of view 116° horizontal, 60° vertical, 142° diagonal, through strong barrel distortion. |
| ToF: ST VL53L8CX | Front of the head | 8×8 zones over 45° × 45°, about 4 m. |
| IMU: ST LSM6DSV16X | Head, on the face board | Fuses its own orientation. `[head_imu]` in `robotd.toml`. |
| IMU: ST LSM6DSV16X | Trunk, on the `imu_to_dxl` board | On the servo bus, read in the control loop's tick. |
| NFC reader: ST ST25R100 | Head | Two antennas, each under a zone marked NFC: the top of the head, for tags, and the beak, for accessories like the e-ink display. [`nfc-tags.md`](nfc-tags.md) |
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

Fifteen Robotis Dynamixel [XL330-M288-T](https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/)
on one daisy-chained half-duplex UART, with the trunk IMU board as a sixteenth device. The control
loop runs at 50 Hz. The bus, firmware (v46 or newer), and what a swapped-in servo goes through
are [`design/robotd-design.md`](../design/robotd-design.md).

| XL330-M288-T, Robotis' figures | |
|---|---|
| Rated supply | 5 V |
| Stall torque | 0.52 N·m at 5 V |
| No-load speed | 103 rpm at 5 V |
| Gear ratio | 288.35 : 1 |
| Position sensor | Contactless absolute encoder, 4096 steps a turn |
| Weight | 18 g |

The ID of each joint is [`JOINT_IDS`](../../duck-ipc-proto/src/lib.rs), and it is printed on the
servo:

| | Hip yaw | Hip roll | Hip pitch | Knee | Ankle |
|---|---|---|---|---|---|
| Right leg | 10 | 11 | 12 | 13 | 14 |
| Left leg | 20 | 21 | 22 | 23 | 24 |

| Neck pitch | Head pitch | Head yaw | Head roll | Beak |
|---|---|---|---|---|
| 30 | 31 | 32 | 33 | 34 |

## Audio

A mono speaker, 2 W into 4 Ω, in the head, on the main board's RK809 codec. Volume is `[audio]`
in `robotd.toml`.

## Lights, button and port

Each one by the label printed beside it. What a light shows, and which daemon drives it, is
[`design/architecture.md` §3.2](../design/architecture.md).

| Label | Where | What |
|---|---|---|
| LIGHT | Face | RGB flashlight. The pad's Home button toggles it. |
| REC | Face | Red camera LED: on while the picture leaves the robot. |
| LIDAR, MIC | Face | Windows for the ToF and the microphone. |
| RESET | Face | The face button, behind a hole that takes a pin. See below. |
| NFC | Face and top of the head | The two antenna zones. |
| SYSTEM | Head, right side | Status LED, green and red: `robot.health`. |
| RADIO | Head, right side | Network LED, green and blue: wifi, or the gamepad's Bluetooth. |
| Battery icon | Head, left side | Three-step battery gauge. |
| Power button | Body, top | On and off. |
| PWR | Body, top | White while the robot is on. |
| CHG | Body, top | The charger's LED. See Power. |
| CHARGE, 5 V ⎓ 2 A | Body, back | USB-C, for charging. |

The **face button** is printed RESET but does not reset the robot. Held for 5 s, it opens ssh on
wifi for 30 minutes, with a honk; the RADIO LED blinks blue while it is open. That is
[`configd/src/wifi_ssh.rs`](../../configd/src/wifi_ssh.rs). It does not pair a gamepad: a tag
does, or `robotctl pad pair` ([`pair-a-gamepad.md`](pair-a-gamepad.md)).

## Power

| | |
|---|---|
| Battery | Sony NP-F550 form factor: 2S Li-ion, 7.2 V nominal, 2600 mAh. Removable, under the body. |
| Runtime | Up to 3 hours, depending on use. |
| Charging | In the robot, from USB-C at 5 V ⎓ 2 A; or out of it, in the Charger pack's dual charger. |
| Gauge | The servos are fed the pack, so the bus voltage is the battery's. Linear from it, 6.6 V empty to 8.2 V full under load: [`battery_percent`](../../duck-control/src/model.rs). |

The CHG LED is one red and green LED (both on looks orange) driven by the charger chip. No
software reads or writes it:

| Charger | Red | Green |
|---|---|---|
| Charging | On | Off |
| Charged | Off | On |
| Input overvoltage, battery short circuit | Blinking 1 Hz | Off |
| Charger connected, no battery | Blinking 1–4 Hz | On |
| Anything else | Off | Off |

## In the box

| Pack | Contents |
|---|---|
| Microduck | The robot, assembled. A battery, a USB-C cable, a Bluetooth gamepad. |
| Accessory | A laser, two roller skates, a ball, an NFC e-ink polaroid, ten NFC tags. |
| Charger | A two-slot charger and two batteries. |
| Dev | Three spare XL330-M288-T, two batteries, a two-slot charger, ten NFC tags, a screwdriver, five servo cables. |

Pairing the gamepad: [`pair-a-gamepad.md`](pair-a-gamepad.md).

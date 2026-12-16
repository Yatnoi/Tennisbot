# Motor controller firmware (V4)

One STM32F103 + DRV8313 per wheel, running SimpleFOC. The Raspberry Pi talks to both over I2C bus 1.

| Wheel | I2C address | Sketch |
|-------|-------------|--------|
| Left  | `0x10` | `TennisBot_V4_2/TennisBot_V4_2.ino` with `ADDRESS=0x10` |
| Right | `0x11` | `TennisBot_V4_2/TennisBot_V4_2.ino` with `ADDRESS=0x11` |

`TennisBot_V4_1/` (stored calibration, 3 V ceiling) and `TennisBot_Left_V4/` (V4) are earlier versions, kept for rolling back.

## V4.2: higher voltage ceiling

V4.2 is V4.1 with the motor voltage ceiling raised from 3.0 V to 6.0 V, and the share of the supply the host may ask for raised from 1/4 to 45% (sine PWM can apply at most half the supply). On a 12 V supply that allows up to 5.4 V; on a 4S pack (14.8 V or more), the full 6.0 V. At about 117 RPM per volt, 3 V limits the robot to about 1.3 m/s, while 5.4 V and up reach the 467 RPM speed limit (about 1.96 m/s). The ROB-27477 is rated 12 V and 1.1 A continuous; at about 7 ohm (estimated from its ratings) 6 V draws about 0.8 A at stall, under the rated current. Nothing else changed; the protocol is the same, so the host needs no update. `voltage_cap` in `base.yaml` chooses the ceiling actually used, so the step up can be gradual.

## V4.1: stored calibration

V4.1 adds one command, `SET_ZERO` (0x18): `[0x18, direction int8 (+1/-1), electrical zero in centidegrees u16]`. The motor becomes READY without the calibration sweep. The encoder is absolute, so the zero stays the same unless a motor, magnet or encoder is moved or swapped. The host sends it at start-up and after every fault. The sweep is unreliable with the wheels on the ground, so this is what lets the robot recover by itself on court. `CALIBRATE` still works for re-measuring. V4 firmware ignores `SET_ZERO`, and the host then falls back to the sweep.

Flashing (Windows, Arduino IDE, STM32duino 3.1.0, SimpleFOC 2.3.5):

1. Open `TennisBot_V4_2/TennisBot_V4_2.ino`, set `ADDRESS=0x10`, and flash the **left** board.
2. Set `ADDRESS=0x11` and flash the **right** board.
3. On the Pi, with the wheels lifted, run `ros2 run tennisbot_base motor_cli calibrate`. Paste the four printed lines into `base.yaml` under `base_node`. (Not needed when going from V4.1 to V4.2: the stored zeros stay valid.)

Toolchain: STM32duino 3.1.0, SimpleFOC 2.3.5.

Things the host software has to know:

- Settings live in RAM only. After every power-up the host must send `CONFIG`, then `SET_ZERO` (V4.1) or `CALIBRATE`, before it can `ARM`.
- Any latched fault (including the 200 ms command watchdog) clears the calibration. Recovery is `CLEAR_FAULT`, then `SET_ZERO` (V4.1) or calibrate again.
- `STOP` keeps the calibration. Send `STOP` when idle instead of letting the watchdog expire.
- A zero RPM command coasts (gate off); it does not brake.

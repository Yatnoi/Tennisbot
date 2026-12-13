# Motor controller firmware (V4)

One STM32F103 + DRV8313 per wheel, running SimpleFOC. The Raspberry Pi talks to both over I2C bus 1.

| Wheel | I2C address | Sketch |
|-------|-------------|--------|
| Left  | `0x10` | `TennisBot_Left_V4/TennisBot_Left_V4.ino` |
| Right | `0x11` | same sketch with `ADDRESS=0x11` |

Toolchain: STM32duino 3.1.0, SimpleFOC 2.3.5.

Things the host software has to know:

- Settings live in RAM only. After every power-up the host must send `CONFIG` and `CALIBRATE` before it can `ARM`.
- Any latched fault (including the 200 ms command watchdog) clears the calibration. Recovery is `CLEAR_FAULT`, then calibrate again.
- `STOP` keeps the calibration. Send `STOP` when idle instead of letting the watchdog expire.
- A zero RPM command coasts (gate off); it does not brake.

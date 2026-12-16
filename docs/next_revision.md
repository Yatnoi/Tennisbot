# Next hardware revision

A running list of improvements for the next version of TennisBot. Add each one as it comes up, with the date and the reason.

| # | Change | Why | Added |
|---|--------|-----|-------|
| 1 | **IMU properly built in:** mount and wire the MPU6500 securely (soldered or locking connectors, not loose jumpers) | Its loose connection gave intermittent reads, hung the I2C bus (motors included), and slow reads tripped the motor watchdog during a turn | 2026-12-15 |
| 2 | **Servo on a hardware PWM pin:** arm signal on physical pin 12 (GPIO18), not pin 23 (GPIO11) | Software PWM timing wobbles, so the servo jitters while holding the arm closed. Hardware PWM holds steady. | 2026-12-16 |
| 3 | **Battery management (BMS):** a 4S BMS with low-voltage cutoff, plus battery voltage monitoring the Pi can read | The pack has no protection or monitoring: it was run down to about 2.5 V per cell on 2026-12-12 (both drivers faulted). At an estimated 4–5 hours per charge, over-draining is easy. The owner is designing one. | 2026-12-16 |

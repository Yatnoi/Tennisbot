# Next hardware revision

A running list of improvements for the next version of TennisBot. Add each one as it comes up, with the date and the reason.

| # | Change | Why | Added |
|---|--------|-----|-------|
| 1 | **IMU properly built in:** mount and wire the MPU6500 securely (soldered or locking connectors, not loose jumpers) | Its loose connection gave intermittent reads, hung the I2C bus (motors included), and slow reads tripped the motor watchdog during a turn | 2026-12-15 |
| 2 | **Servo on a hardware PWM pin:** arm signal on physical pin 12 (GPIO18), not pin 23 (GPIO11) | Software PWM timing wobbles, so the servo jitters while holding the arm closed. Hardware PWM holds steady. | 2026-12-16 |

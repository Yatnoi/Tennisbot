"""SG90 hobby servo on a Raspberry Pi GPIO pin, using lgpio software PWM."""
import time


class Servo:
    """Drive a servo by pulse width (about 500 to 2500 microseconds for an SG90)."""

    def __init__(self, gpio, chip=0):
        import lgpio
        self._lgpio = lgpio
        self.gpio = gpio
        self._handle = lgpio.gpiochip_open(chip)
        lgpio.gpio_claim_output(self._handle, gpio)
        self._active = False
        self._pulse = None          # last commanded position; None until the first move

    def move(self, pulse_us, hold=True, travel_s=0.5):
        """Go to a position, ramping smoothly over travel_s from the last one.

        The first move jumps, since the starting position is unknown.
        With hold=False the signal stops once there: no jitter, but no holding force.
        """
        start = pulse_us if self._pulse is None else self._pulse
        steps = max(1, round(travel_s / 0.02))      # one step per 20 ms servo frame
        for i in range(1, steps + 1):
            self._lgpio.tx_servo(self._handle, self.gpio,
                                 round(start + (pulse_us - start) * i / steps))
            time.sleep(travel_s / steps)
        self._pulse = pulse_us
        self._active = True
        if not hold:
            time.sleep(0.2)     # let it finish settling
            self.release()

    def release(self):
        # The installed lgpio rejects tx_servo(..., 0) and rejects stopping twice
        # ('bad PWM micros'), so stop with tx_pwm, and only while pulses are running.
        if self._active:
            self._lgpio.tx_pwm(self._handle, self.gpio, 0, 0)
            self._active = False

    def close(self):
        self.release()
        self._lgpio.gpiochip_close(self._handle)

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

    def move(self, pulse_us, hold=True, travel_s=0.5):
        """Go to a position.

        With hold=False the signal stops after travel_s: no jitter, but no holding force.
        """
        self._lgpio.tx_servo(self._handle, self.gpio, int(pulse_us))
        if not hold:
            time.sleep(travel_s)
            self.release()

    def release(self):
        self._lgpio.tx_servo(self._handle, self.gpio, 0)

    def close(self):
        self.release()
        self._lgpio.gpiochip_close(self._handle)

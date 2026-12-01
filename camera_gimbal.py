import math


CAMERA_PINS = {'pan': 11, 'tilt': 9}


def validate_pose(pan, tilt):
    for name, value, minimum in (('pan', pan, 0), ('tilt', tilt, 45)):
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not minimum <= value <= 180:
            raise ValueError('Camera %s must be within %d..180 degrees' % (name, minimum))


class CameraGimbal:
    def __init__(self, emit, stop, motors_active=lambda: False):
        self.emit = emit
        self.stop = stop
        self.motors_active = motors_active
        self.gpio = None
        self.pwms = {}
        self.initialized = []
        self.position = None

    def initialize(self, gpio=None):
        if self.stop.is_set():
            raise InterruptedError('Stop requested before camera positioning')
        if self.gpio is not None:
            raise RuntimeError('Camera servos are already initialized')
        if gpio is None:
            import RPi.GPIO as gpio
        self.gpio = gpio
        gpio.setmode(gpio.BCM)
        gpio.setwarnings(False)
        for axis, pin in CAMERA_PINS.items():
            gpio.setup(pin, gpio.OUT, initial=gpio.LOW)
            self.initialized.append(pin)
            pwm = gpio.PWM(pin, 50)
            self.pwms[axis] = pwm
            pwm.start(0)
        self.emit('camera_servo_initialized', pins_bcm=CAMERA_PINS, frequency_hz=50)

    def check_motion(self):
        if self.stop.is_set():
            raise InterruptedError('Stop requested during camera positioning')
        if self.motors_active():
            raise RuntimeError('Camera positioning requires stopped motors')

    def wait(self, seconds):
        if self.stop.wait(seconds):
            raise InterruptedError('Stop requested during camera positioning')
        self.check_motion()

    def point(self, pan, tilt):
        validate_pose(pan, tilt)
        self.check_motion()
        if set(self.pwms) != set(CAMERA_PINS):
            raise RuntimeError('Camera servos are not initialized')
        target = (pan, tilt)
        if target == self.position:
            self.emit('camera_pose_ready', pan_deg=pan, tilt_deg=tilt, unchanged=True)
            return
        self.emit('camera_pose_start', previous_deg=self.position, pan_deg=pan, tilt_deg=tilt)
        start = self.position
        steps = 1 if start is None else max(1, math.ceil(max(abs(a-b) for a, b in zip(start, target)) / 3))
        try:
            for step in range(1, steps + 1):
                self.check_motion()
                pose = target if start is None else tuple(a + (b-a) * step / steps for a, b in zip(start, target))
                for axis, value in zip(('pan', 'tilt'), pose):
                    self.pwms[axis].ChangeDutyCycle(2.5 + 10 * value / 180)
                self.wait(0.02)
            self.wait(0.5)
            self.position = target
            self.emit('camera_pose_ready', pan_deg=pan, tilt_deg=tilt, unchanged=False)
        except Exception:
            self.close()
            raise

    def close(self):
        errors = []
        for pwm in self.pwms.values():
            try:
                pwm.stop()
            except Exception as exc:
                errors.append(str(exc))
        self.pwms.clear()
        if self.gpio is not None and self.initialized:
            try:
                self.gpio.cleanup(self.initialized)
            except Exception as exc:
                errors.append(str(exc))
        self.initialized = []
        self.gpio = None
        self.position = None
        self.emit('camera_servo_closed', errors=errors)
        if errors:
            raise RuntimeError('Camera servo cleanup failed: ' + '; '.join(errors))

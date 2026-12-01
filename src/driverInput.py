import math

from wpilib import Timer
from wpimath import apply_deadband


class DriveInputFilter:
    """Turns raw driver stick values into field-relative velocity targets.

    Pipeline, run once per loop:
      1. Radial deadband: the deadband is applied to the left stick's distance
         from center, not to each axis separately. Per-axis deadbands snap
         slightly-diagonal pushes onto the X/Y axes; a radial one doesn't.
         The output is rescaled so it ramps smoothly from 0 at the deadband
         edge (no jump).
      2. Response curve: magnitude ** exponent (3 = cubic) for fine control
         near center while still reaching full speed. Direction is untouched.
      3. Scale to the current max speed (speed mode * top speed).
      4. Acceleration limit: the velocity target can change by at most
         maxLinearAccel * dt per loop, as a 2D vector, so changes of direction
         are limited too. Rotation gets its own limit. This replaces the old
         low-pass filter with something tunable in real units (m/s^2), and it
         also smooths out speed-mode changes.
    """

    def __init__(
        self,
        deadband: float,
        translationExponent: float,
        rotationExponent: float,
        maxLinearAccel: float,
        maxAngularAccel: float,
    ) -> None:
        """
        :param deadband: stick deadband (0 to 1), radial for translation
        :param translationExponent: response curve for translation (1 = linear)
        :param rotationExponent: response curve for rotation (1 = linear)
        :param maxLinearAccel: max change in translation command, m/s^2
        :param maxAngularAccel: max change in rotation command, rad/s^2
        """
        self.deadband = deadband
        self.translationExponent = translationExponent
        self.rotationExponent = rotationExponent
        self.maxLinearAccel = maxLinearAccel
        self.maxAngularAccel = maxAngularAccel

        # Current (rate-limited) outputs, field-relative
        self.vx = 0.0  # m/s, + = away from the driver
        self.vy = 0.0  # m/s, + = to the driver's left
        self.omega = 0.0  # rad/s, + = counterclockwise
        self._lastTime: float | None = None

    def reset(self) -> None:
        """Zero the outputs (e.g. when teleop starts)."""
        self.vx = self.vy = self.omega = 0.0
        self._lastTime = None

    def shapeTranslation(self, x: float, y: float) -> tuple[float, float]:
        """Radial deadband + response curve. Returns (x, y), magnitude 0 to 1."""
        magnitude = math.hypot(x, y)
        if magnitude <= self.deadband:
            return (0.0, 0.0)
        # Rescale [deadband, 1] -> [0, 1], then apply the curve
        scaled = (min(magnitude, 1.0) - self.deadband) / (1.0 - self.deadband)
        shaped = scaled**self.translationExponent
        return (x / magnitude * shaped, y / magnitude * shaped)

    def shapeRotation(self, x: float) -> float:
        """Deadband + response curve for a single axis, keeping the sign."""
        x = apply_deadband(x, self.deadband)
        return math.copysign(abs(x) ** self.rotationExponent, x)

    def calculate(
        self,
        leftX: float,
        leftY: float,
        rightX: float,
        maxLinearSpeed: float,
        maxAngularRate: float,
    ) -> tuple[float, float, float]:
        """Update from raw stick values and return (vx, vy, omega).

        Stick conventions are the gamepad's: right and down are positive.
        """
        # Time since the last call, measured so loop overruns don't make the
        # robot accelerate slower. Clamped so a long pause (disabled, first
        # call) can't allow a big jump.
        now = Timer.get_monotonic_timestamp()
        dt = 0.02 if self._lastTime is None else min(now - self._lastTime, 0.1)
        self._lastTime = now

        # Field X is forward (stick up = negative Y); field Y is left
        # (stick left = negative X); CCW rotation is stick left.
        shapedX, shapedY = self.shapeTranslation(-leftY, -leftX)
        targetVx = shapedX * maxLinearSpeed
        targetVy = shapedY * maxLinearSpeed
        targetOmega = -self.shapeRotation(rightX) * maxAngularRate

        # Limit the change in the translation vector
        dvx = targetVx - self.vx
        dvy = targetVy - self.vy
        dv = math.hypot(dvx, dvy)
        maxDv = self.maxLinearAccel * dt
        if dv > maxDv:
            dvx *= maxDv / dv
            dvy *= maxDv / dv
        self.vx += dvx
        self.vy += dvy

        # Limit the change in rotation rate
        maxDomega = self.maxAngularAccel * dt
        self.omega += max(-maxDomega, min(maxDomega, targetOmega - self.omega))

        return (self.vx, self.vy, self.omega)

import math

from wpimath import DCMotor


class DrivePhysicalConstants:
    """Swerve hardware, gains and current limits, used by generated/tuner_constants.py.

    Modules: SDS MK5n, R3 drive ratio.
      Drive: Kraken X60, TORQUE_CURRENT_FOC output, so drive gains are in AMPS
             and operate on drive motor rotor rotations (before the gear ratio).
      Steer: Kraken X44, VOLTAGE output, so steer gains are in VOLTS and operate
             on azimuth (module) rotations (after the gear ratio).

    kP/kI/kD/kS/kV and the current limits are tuned by hand. kA is calculated
    from the physical properties below (acceleration feedforward, used when a
    request asks for an acceleration, e.g. during path following).
    """

    # ---------------- Motors ----------------
    # Motor models from WPILib (resistance, torque constant, free speed).
    # Use the *_foc versions if the motors are Phoenix Pro licensed, since FOC
    # changes the motor's characteristics. Drive must be FOC because it uses
    # TORQUE_CURRENT_FOC.
    driveMotor: DCMotor = DCMotor.kraken_x60_foc(1)
    steerMotor: DCMotor = DCMotor.kraken_x44_foc(1)

    # ---------------- Geometry (SDS MK5n) ----------------
    robotMass: float = 68.0  # kg, with bumpers and battery
    wheelRadius: float = 0.0508  # m (4 in wheel). Re-measure as the tread wears.

    # R3: (54/16) * (25/32) * (30/15) = 5.2734375, about 5.27:1
    driveGearRatio: float = (54 / 16) * (25 / 32) * (30 / 15)
    steerGearRatio: float = 287 / 11  # about 26.09:1
    # Drive motor rotations per azimuth rotation. The inverse of the first
    # drive stage (16:54) on traditional modules. ESTIMATE: verify with the
    # Tuner X swerve generator's MK5n preset, or measure (lock the wheel, turn
    # the module once, count drive rotor rotations).
    couplingRatio: float = 54 / 16

    driveEfficiency: float = 0.92
    steerEfficiency: float = 0.95

    JDriveRotor: float = 7.28e-5  # kg m^2, Kraken X60 rotor inertia
    # kg m^2, Kraken X44 rotor inertia. TODO: not published; this is the X60
    # value as a placeholder (the X44 rotor is smaller, so this is high).
    JSteerRotor: float = 7.28e-5
    # kg m^2, inertia of the steering assembly about the steer axis.
    # TODO: this value was carried over from the 2026 turret. Replace it with
    # the MK5n's (from CAD). It barely matters: after the ~26:1 reduction the
    # steer rotor inertia dominates.
    JSteerModule: float = 0.00091777 + 0.0004162041 + 0.0039357551

    # ---------------- Drive gains (amps, per drive rotor rotation) ----------------
    driveKP: float = 10.0  # A per (rot/s) of velocity error
    driveKI: float = 0.1  # A per rot of accumulated error
    driveKD: float = 0.01  # A per (rot/s^2)
    driveKS: float = 2.5  # A to overcome static friction
    driveKV: float = 0.01  # A per (rot/s)

    # Robot mass seen at each wheel axle, as an equivalent rotational inertia
    driveJRobot: float = robotMass * wheelRadius**2  # kg m^2
    # Inertia felt by one drive motor: a quarter of the robot through the
    # gearbox, plus the motor's own rotor
    driveJMotor: float = driveJRobot / (4 * driveGearRatio**2 * driveEfficiency) + JDriveRotor
    # Torque = J * alpha and current = torque / kt, per rotor rot/s^2
    driveKA: float = driveJMotor / driveMotor.kt * 2 * math.pi  # A per (rot/s^2)

    # ---------------- Steer gains (volts, per azimuth rotation) ----------------
    steerKP: float = 50.0  # V per azimuth rot of position error
    steerKI: float = 0.0  # V per (rot * s)
    steerKD: float = 0.0  # V per (rot/s)
    steerKS: float = 0.2  # V to overcome static friction
    steerKV: float = 0.0  # V per (rot/s)

    # Inertia felt by the steer motor: the steering assembly through the
    # gearbox plus the motor's own rotor
    steerJMotor: float = JSteerModule / (steerGearRatio**2 * steerEfficiency) + JSteerRotor
    # 1 azimuth rot/s^2 = steerGearRatio rotor rot/s^2. The torque needed for
    # that is J * alpha, which takes current = torque / kt, which takes
    # voltage = current * R.
    steerKA: float = (
        steerJMotor * steerGearRatio * 2 * math.pi / steerMotor.kt * steerMotor.r
    )  # V per (azimuth rot/s^2)

    # ---------------- Current limits (amps, per motor) ----------------
    # Slip current: the max stator current per drive motor before the wheel
    # slips. Phoenix uses it as each drive motor's stator limit AND torque
    # current limit (it overrides any drive stator limit). It's per motor, not
    # for the whole drivetrain. TODO: 30 A caps acceleration at roughly
    # 3.3 m/s^2. Measure the real slip current (drive into a wall, ramp current
    # until the wheels spin); it's usually 60-80 A.
    driveSlipCurrent: float = 30.0
    driveSupplyCurrentLimit: float = 40.0
    steerStatorCurrentLimit: float = 30.0
    steerSupplyCurrentLimit: float = 40.0

    # Theoretical top speed at 12 V (m/s): motor free speed through the gearing
    speedAt12Volts: float = (
        driveMotor.free_speed / driveGearRatio * wheelRadius
    )  # rad/s at the wheel * radius

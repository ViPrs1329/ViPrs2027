# RobotPy 2027 (v2027.1.0b1) & SystemCore Reference

## Environment & Hardware Target
- **Target Controller:** Limelight **SystemCore** (replaces roboRIO; ARM64 Linux host + RP2350 real-time I/O). Do NOT generate roboRIO-specific code, paths, or hardware workarounds.
- **RobotPy Version:** `2027.1.0b1` (Python 3.15.1 on SystemCore).
- **Verification Rule:** Because 2027 introduces major breaking changes across WPILib and RobotPy, **never guess signatures from 2024–2026 training data**. Before using unfamiliar 2027 classes or vendor wrappers, inspect the installed stubs/modules via `python -c "import wpilib; help(...)"` or check `.venv` site-packages.

## Critical 2027 Breaking Changes (Do NOT Use Legacy APIs)

### 1. Robot Lifecycle & Modes
- **No `robotInit()`:** `TimedRobot.robotInit()` was removed. Perform all initialization inside `__init__(self)` (calling `super().__init__()`).
- **"Test" Mode Renamed to "Utility":** `testInit()` / `testPeriodic()` / `isTest()` are replaced by **Utility** mode equivalents.
- **Mode Hooks Renamed (Silent Breaking Change!):** As of `2027.1.0b1`, `*_init` / `*_exit` are `*_start` / `*_end` (`teleop_start`, `disabled_end`, `simulation_start`, ...). The old names are never called and raise no error. `enabled_periodic()` was added. `robot_periodic()` runs *after* the mode's periodic.
- **OpMode Support:** WPILib 2027 supports an `OpMode` framework alongside `TimedRobot`.

### 2. DriverStation & Match State Split
- `DriverStation` was split into smaller classes—primarily **`MatchState`** and **`RobotState`**. Do not look for alliance, match time, or enabled/mode queries on a monolithic `DriverStation` class.
- `FMSInfo` NetworkTables table is renamed to `DriverStation`.
- `DriverStationDisplay` is available for ANSI-capable text output on the new 2027 cross-platform Driver Station.

### 3. Time & Clock Units (Silent Breaking Change!)
- **Nanoseconds, NOT Microseconds:** Raw integer timestamps from `RobotController.getTime()`, `RobotController.getMonotonicTime()`, `wpiutil` `now()`, `ntcore` `now()`, and `cscore` timestamps now return **nanoseconds** instead of microseconds. (WPILog and NT network wire formats still use microseconds internally).
- **FPGA Clock Renamed:** References to "FPGA time/clock" are renamed to **monotonic clock**.
- `Timer.createStarted()` is available as a convenience factory.

### 4. Motors, Drivers & Hardware I/O
- **Removed Motor Controllers:** `MotorControllerGroup`, `Talon` (PWM), `VictorSP`, `Jaguar`, and `NidecDynamo` are removed. Use vendor follower configs instead of `MotorControllerGroup`.
- **MotorController API:**
  - `set()` is renamed to `setThrottle()`.
  - `stopMotor()` is removed, and `disable()` was too in `2027.1.0b1`; use `set_throttle(0)`. (Phoenix `TalonFX` still has `stop_motor()`, but no `disable()`.)
- **Drivers Library:** PWM motor controllers moved into the new `drivers` library (`robotpy-native-wpilib-drivers`).
- **SystemCore I/O Constraints:** SystemCore has **5 CAN-FD buses** and **6 reconfigurable SmartIO ports** (no legacy 10 PWM + 10 DIO + Relay + MXP banks). Note that SystemCore I2C uses Qwiic/Control Hub pinout (SDA/SCL swapped compared to roboRIO).

### 5. Gamepads & HID
- **Unified `Gamepad` + Individual Classes:** `Gamepad` is the primary SDL-backed controller class (with individual classes like `XboxController` restored in Alpha 7).
- **Directional Face Buttons:** Face-button trigger APIs use directional names (`faceUp`, `faceDown`, `faceLeft`, `faceRight`) rather than vendor-specific letters/shapes.
- **Default Deadband:** Gamepads include a default deadband out of the box.
- **POV Enums:** POV/D-pad values use enums instead of raw degree integers.
- **Alerts:** Joystick unplugged/missing warnings now emit as `Alert` objects (moved to `wpiutil`).

### 6. Commands, Kinematics & Math
- **Commands v2:**
  - `Command.schedule()` is deprecated (use `CommandScheduler.getInstance().schedule(cmd)`).
  - `RamseteCommand`, `MecanumControllerCommand`, and `SwerveControllerCommand` are removed.
  - `Subsystem.idle()` and `Trigger.ifTrue(...)` were added.
- **Kinematics & Geometry:**
  - **Field Coordinates Changed (Silent Breaking Change!):** As of `2027.1.0b1`, the field origin is the **center of the field** with **+X toward the blue alliance wall**. Red drivers face 0°, blue drivers face 180°. Never reuse 2026 field poses.
  - Swerve and differential kinematics functions are immutable.
  - `Speeds` is renamed to `Velocities` in method signatures where appropriate.
  - `Pose2d.exp(Twist2d)` / `Pose3d.exp(Twist3d)` is replaced by `pose.plus(twist.exp())`.
  - `Translation2d` / `Translation3d` add vector product and squared length operations.
  - `Preferences` moved from `util` to `preferences`.

### 7. Vendor Libraries (Phoenix 6 / REV / PathPlanner)
- **Phoenix 6 (2027):** Device constructors accepting a `CANBus` string were removed—pass a `CANBus` object instead. Note that SystemCore exposes 5 native CAN buses.

## Commands & Workflow
- **Run tests / sim:** `python -m robotpy test` / `python -m robotpy sim`
- **Deploy to SystemCore:** `python -m robotpy sync`
- **Introspect 2027 APIs:** Always check `dir()` / `inspect.signature()` on local `2027.1.0b1` packages before writing boilerplate for moved classes.

## Phoenix 6 (`v27.0.0b1`) & CAN Topology (2027 SystemCore)

- **Installed Version:** `phoenix6==27.0.0b1` (requires matching device firmware; confirm the version in Phoenix Tuner X. Firmware from 2026 `26.3.x` or the `26.70.x` alphas should be updated).
- **SystemCore Native CAN-FD Buses (0-indexed):**
  - SystemCore exposes **5 onboard CAN-FD buses** named **`can_s0` through `can_s4`** (indices `0`–`4`).
  - *(Note: MotionCore buses `can_d0`–`can_d19` map to indices `5`–`24` if used).*
  - **Explicit Bus Rule:** Always specify the `CANBus` explicitly—never rely on a default parameterless `CANBus()` constructor, as defaults vary across frameworks (`can_s0` vs. `can_s2`).
- **CANivore Support:**
  - USB **CANivores** remain legal and supported in 2027 (e.g., for legacy CANivore Pro licensing or >5 buses). Reference a CANivore by its configured name via `CANBus("<canivore_name>")`.

### Critical Phoenix 6 2027 Breaking Changes (Do NOT Use Legacy APIs)

1. **No Raw String CAN Bus Arguments in Device Constructors:**
   - Device constructors accepting a raw bus string (e.g., `TalonFX(1, "can_s0")` or `TalonFX(1, "rio")`) are **removed**. Always pass a `CANBus` instance:
     ```python
     from phoenix6 import CANBus
     from phoenix6.hardware import TalonFX
     from wpilib import CANPort

     # By bus name ("can_s0"-"can_s4" or CANivore name):
     motor = TalonFX(1, CANBus("can_s0"))

     # Or via WPILib CANPort enum (replaces removed CANBus.systemcore(int)):
     motor = TalonFX(1, CANBus(CANPort.CAN_S0))
     ```
2. **`CANBus.systemcore(int)` Removed:**
   - Replaced by `CANBus(CANPort)` using WPILib's `CANPort` enum.
3. **`HootReplay` API Replaced:**
   - Static `HootReplay.load_file()` / `HootReplay.close_file()` and `CANBus` constructors taking a hoot log path were **removed**.
   - Instantiate `replay = HootReplay("<path>")` **before** constructing any hardware devices, and call `replay.close()` when finished.
4. **Unified `.hoot` Logs & `SignalLogger` Signature:**
   - All CAN buses now record into a single unified `.hoot` file (requires `owlet` `26.70.0`+ for conversion).
   - `SignalLogger` logging methods now take an optional **timestamp** (in seconds/monotonic units) as the final parameter instead of a latency value.

5. **Swerve API (new in `27.0.0b1`):**
   - `SwerveDrivetrain` takes a Pigeon type after the encoder type: `(TalonFX, TalonFX, CANcoder, Pigeon2, constants, modules)`.
   - `SwerveDrivetrainConstants` **defaults to a Pigeon 3**. Set `.with_pigeon_type(swerve.PigeonArrangement.PIGEON2)`; `with_pigeon2_id/configs` are now `with_pigeon_id/configs`.
   - Motor arrangements name the motor: `TALON_FX_INTEGRATED_KRAKEN_X60` / `TALON_FX_INTEGRATED_KRAKEN_X44`.
   - `set_operator_forward_direction()` takes an `Alliance`, not a `Rotation2d` (**passing a `Rotation2d` doesn't raise; it silently acts as red**). Use `set_operator_forward_direction_custom()` for a custom angle.

6. **Shared Config Bug in `27.0.0b1` (Dangerous!):** `configs.TalonFXConfiguration()` (and the CANcoder/Pigeon/etc. ones) share inner objects between instances, so configs leak between motors and can cause runaway. Always use `freshConfig(configs.X)` from `src/phoenixConfigs.py`.

### Robot CAN Bus Assignment Map
<!-- Update these assignments to match your robot's actual wiring -->
- `can_s0` (Bus 0): Drivetrain / Swerve modules & Pigeon 2.0
- `can_s1` (Bus 1): Superstructure / Mechanisms
- `can_s2` (Bus 2): Spare / Auxiliary
- `can_s3` (Bus 3): Spare / Auxiliary
- `can_s4` (Bus 4): Spare / Auxiliary

# About the Robot
## CAN Topology
- Our swerve drivetrain runs off of CAN bus 0
- Everything else will use one of the other 4 CAN busses on the Systemcore
- Currently, we have just pulled it over from the 2026 robot so CANIDs and busses are subject to change

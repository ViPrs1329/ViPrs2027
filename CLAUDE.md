# RobotPy 2027 (v2027.0.0a8) & SystemCore Reference

## Environment & Hardware Target
- **Target Controller:** Limelight **SystemCore** (replaces roboRIO; ARM64 Linux host + RP2350 real-time I/O). Do NOT generate roboRIO-specific code, paths, or hardware workarounds.
- **RobotPy Version:** `2027.0.0a8` (Python 3.15.1 on SystemCore).
- **Verification Rule:** Because 2027 introduces major breaking changes across WPILib and RobotPy, **never guess signatures from 2024–2026 training data**. Before using unfamiliar 2027 classes or vendor wrappers, inspect the installed stubs/modules via `python -c "import wpilib; help(...)"` or check `.venv` site-packages.

## Critical 2027 Breaking Changes (Do NOT Use Legacy APIs)

### 1. Robot Lifecycle & Modes
- **No `robotInit()`:** `TimedRobot.robotInit()` was removed. Perform all initialization inside `__init__(self)` (calling `super().__init__()`).
- **"Test" Mode Renamed to "Utility":** `testInit()` / `testPeriodic()` / `isTest()` are replaced by **Utility** mode equivalents.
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
  - `stopMotor()` is removed; use `disable()` instead.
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
  - Swerve and differential kinematics functions are immutable.
  - `Speeds` is renamed to `Velocities` in method signatures where appropriate.
  - `Pose2d.exp(Twist2d)` / `Pose3d.exp(Twist3d)` is replaced by `pose.plus(twist.exp())`.
  - `Translation2d` / `Translation3d` add vector product and squared length operations.
  - `Preferences` moved from `util` to `preferences`.

### 7. Vendor Libraries (Phoenix 6 / REV / PathPlanner)
- **Phoenix 6 (2027 alphas):** Device constructors accepting a `CANBus` string were removed—pass a `CANBus` object instead. Note that SystemCore exposes 5 native CAN buses.

## Commands & Workflow
- **Run tests / sim:** `python -m robotpy test` / `python -m robotpy sim`
- **Deploy to SystemCore:** `python -m robotpy sync`
- **Introspect 2027 APIs:** Always check `dir()` / `inspect.signature()` on local `2027.0.0a8` packages before writing boilerplate for moved classes.

# About the Robot
## CAN Topology
- Our swerve drivetrain runs off of CAN bus 0
- Everything else will use one of the other 4 CAN busses on the Systemcore
- Currently, we have just pulled it over from the 2026 robot so CANIDs and busses are subject to change

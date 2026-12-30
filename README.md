# ViPrs2027

Robot code for the 2027 season, written in Python with **RobotPy 2027** (`2027.1.0b1`) for the **Limelight SystemCore** controller (the roboRIO's replacement).

Right now the robot is a **swerve drivebase** (SDS MK5n modules, R3 ratio, Kraken X60 drive and Kraken X44 steer), plus a template subsystem and command ("Boiler") to copy when adding mechanisms.

> **New here?** Read [How the code runs](#how-the-code-runs) first, then [File guide](#file-guide). [Adding a new mechanism](#adding-a-new-mechanism) walks through making your own subsystem.

---

## Contents

- [Quick start](#quick-start)
- [How the code runs](#how-the-code-runs)
- [File guide](#file-guide)
- [Controls](#controls)
- [Driver input pipeline](#driver-input-pipeline)
- [Tuning PID from the dashboard](#tuning-pid-from-the-dashboard)
- [Mechanism motor settings (motors.json)](#mechanism-motor-settings-motorsjson)
- [Swerve configuration](#swerve-configuration)
- [CAN bus layout](#can-bus-layout)
- [Telemetry and logging](#telemetry-and-logging)
- [Adding a new mechanism](#adding-a-new-mechanism)
- [Keeping the loop fast](#keeping-the-loop-fast)
- [2027 gotchas](#2027-gotchas)
- [Still to do this season](#still-to-do-this-season)

---

## Quick start

Commands are given for **macOS**, **Windows 11** and **Linux (Ubuntu 24.04 / 26.04)**. Once the virtual environment is activated, the `robotpy` commands are the same everywhere; only the setup and activation steps differ.

**All `robotpy` commands must be run from inside `src/`**, because that's where `robot.py` and `pyproject.toml` live. From the repo root, you'll get "robot.py does not exist".

### 1. One-time setup

You need **Python 3.15**, the same version that runs on the SystemCore, plus git. Run these from the repo root (`ViPrs2027/`).

**What gets installed:**

- **`robotpy[all]`** installs WPILib, commands v2, the simulator GUI and the rest of RobotPy. The `[all]` part needs quotes on some systems, because the shell there treats `[...]` as a filename pattern:

  | OS / shell | Command |
  |---|---|
  | Windows 11 (PowerShell or Command Prompt) | `pip install robotpy[all]` |
  | macOS (zsh, the default) | `pip install "robotpy[all]"` |
  | Linux (bash) | `pip install "robotpy[all]"` (quotes are safest) |

- **Vendor libraries are separate pip packages** and are *not* included in `robotpy[all]`:
  - **Phoenix 6 (CTRE):** `pip install phoenix6==27.0.0b1`. The motor, CANcoder and Pigeon firmware has to match this version, so update the devices in Phoenix Tuner X whenever it changes.
  - **PathPlannerLib:** `pip install robotpy-pathplannerlib`. ⚠️ As of this writing there is **no 2027 release**; the latest (2026.1.2) targets the 2026 API and won't work here. Install it once a 2027 version is out, and add it to `requires` in `src/pyproject.toml`.

Pin the versions to match `src/pyproject.toml` (that's what gets installed on the robot). Running `python -m robotpy sync` installs exactly what's listed there, so it's the easiest way to stay matched.

**macOS** (Terminal):

```bash
brew install python@3.15
python3.15 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
pip install "robotpy[all]==2027.1.0b1"
pip install phoenix6==27.0.0b1
cd src
python -m robotpy sync
```

**Windows 11** (PowerShell):

```powershell
winget install Python.Python.3.15
py -3.15 -m venv .venv
.\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip
pip install robotpy[all]==2027.1.0b1
pip install phoenix6==27.0.0b1
cd src
python -m robotpy sync
```

If activation fails with "running scripts is disabled on this system", run this once, then try again:

```powershell
Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
```

**Linux (Ubuntu 24.04 / 26.04)** (Terminal). Ubuntu's own Python isn't 3.15, so install it from the deadsnakes PPA:

```bash
sudo add-apt-repository ppa:deadsnakes/ppa
sudo apt update
sudo apt install python3.15 python3.15-venv
python3.15 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
pip install "robotpy[all]==2027.1.0b1"
pip install phoenix6==27.0.0b1
cd src
python -m robotpy sync
```

`robotpy sync` reads `src/pyproject.toml`, installs the right RobotPy version, components and vendor libraries on your computer, and downloads the matching packages for the SystemCore. **Re-run it whenever `pyproject.toml` changes**, and run it *before* connecting to the robot's network: deploying needs those downloaded packages, and the robot network has no internet.

**Upgrading Python later:** a venv is tied to the Python it was made with. To switch versions, delete `.venv` and redo the steps above.

### 2. Activate the virtual environment (every new terminal)

| OS | From the repo root |
|---|---|
| macOS / Linux | `source .venv/bin/activate` |
| Windows 11 (PowerShell) | `.\.venv\Scripts\Activate.ps1` |
| Windows 11 (Command Prompt) | `.venv\Scripts\activate.bat` |

Your prompt shows `(.venv)` when it's active. Type `deactivate` to leave it.

### 3. Everyday commands (all OSes, from `src/`, venv active)

| What | Command |
|---|---|
| Run the simulator (with the sim GUI) | `python -m robotpy sim` |
| Run the tests | `python -m robotpy test` |
| Deploy to the robot | `python -m robotpy deploy` |
| Deploy without running tests | `python -m robotpy deploy --skip-tests` |
| Install / update packages from `pyproject.toml` | `python -m robotpy sync` |
| Install a vendor library | `pip install <package>`, then add it to `requires` in `pyproject.toml` |
| See what's deployed on the robot | `python -m robotpy deploy-info` |
| List Python packages on the SystemCore | `python -m robotpy installer list` |
| Install RobotPy onto a fresh SystemCore | `python -m robotpy installer install-python`, then `python -m robotpy installer install robotpy` |

`python -m robotpy` works even when the plain `robotpy` command isn't on your PATH. When the venv is active, plain `robotpy sim` etc. also work.

**Driving in the sim:** in the sim GUI, drag your controller (or the keyboard) from "System Joysticks" into joystick slot **0** (driver). Slot **1** is the operator. Then pick **Teleoperated** in the Robot State panel.

---

## How the code runs

This is a **command-based** robot. The pieces:

- **Subsystems** own hardware: motors, sensors. There's exactly one object per real mechanism, e.g. the drivetrain.
- **Commands** are actions that use subsystems, e.g. "drive with the joysticks" or "spin the boiler motor". A command says which subsystems it needs ("requirements"), so two commands can never fight over the same motor.
- **Triggers / bindings** connect buttons to commands ("while A is held, run X").
- The **CommandScheduler** runs everything: each loop it checks the triggers, starts and stops commands, and calls each running command's `execute()`.

### Startup

```
robot.py  MyRobot.__init__()
  └── RobotContainer()                      robotContainer.py
        ├── creates subsystems              (drivetrain, boiler)
        ├── creates controllers             (driver = port 0, operator = port 1)
        ├── creates the driver input filter (driverInput.py)
        ├── sets up tunable gains           (tuning/tunable.py)
        └── binds buttons to commands
  └── gc.freeze()                           (see "Keeping the loop fast")
```

### Every 20 ms (50 times a second)

```
<mode>_periodic()     → e.g. teleop_periodic(): read sticks → driver input filter
robot_periodic()      → publish drivetrain telemetry
CommandScheduler      → poll buttons, run commands, call each subsystem's periodic()
                        (the drivetrain's default command sends the filtered velocities
                         to the swerve modules)
```

`TimedCommandRobot` runs the scheduler for us, after the mode's periodic function. That's why `teleop_periodic` can update the stick values and the drive command sees them in the same loop.

### Mode changes

| Event | Function | What it does |
|---|---|---|
| Enabled (any mode) | `disabled_end()` | Pushes dashboard-edited gains to the motors ([Tuning](#tuning-pid-from-the-dashboard)) and re-reads [motors.json](#mechanism-motor-settings-motorsjson) |
| Auto starts | `autonomous_start()` | Schedules the auto command (none yet) |
| Auto ends | `autonomous_end()` | Cancels the auto command |
| Teleop starts | `teleop_start()` | Resets the driver input filter to zero |
| Utility starts | `utility_start()` | Cancels all commands ("Utility" was called "Test" before 2027) |

> ⚠️ These hooks were called `*_init` / `*_exit` before 2027.1.0b1. A hook with the wrong name is **silently never called**, so if a mode change does nothing, check its spelling first.

The swerve's own odometry and module control run on a separate **250 Hz** thread inside Phoenix 6, independent of the 20 ms loop.

---

## File guide

```
ViPrs2027/
├── README.md                  ← you are here
├── CLAUDE.md                  2027 API notes and hardware rules (for AI tools, but useful to read)
├── helpfulCommands.md         command cheat sheet
└── src/                       ← everything deployed to the robot
    ├── robot.py               entry point; robot lifecycle (init/periodic per mode)
    ├── robotContainer.py      creates subsystems + controllers, binds buttons
    ├── constants.py           ports, CAN buses, IDs, tuning switches
    ├── robotPhysicalConstants.py  swerve gains, current limits, gear ratios, kA math
    ├── driverInput.py         joystick → velocity pipeline (deadband, curve, accel limit)
    ├── phoenixConfigs.py      freshConfig(): works around a Phoenix 6 beta config bug
    ├── driveTelemetry.py      publishes drivetrain state to NetworkTables + logs
    ├── pyproject.toml         RobotPy version + packages to install on the robot
    ├── generated/
    │   └── tuner_constants.py swerve hardware config (IDs, offsets, inversions) + builds the drivetrain
    ├── subsystems/
    │   ├── krakenDriveSubsystem.py  CommandSwerveDrivetrain: the swerve as a Subsystem
    │   └── boilerSubsystem.py       TEMPLATE subsystem: copy this for new mechanisms
    ├── commands/
    │   └── boilerCommand.py         TEMPLATE command: copy this for new commands
    ├── tuning/
    │   ├── tunable.py         dashboard-editable numbers and PID gains
    │   └── motorConfigs.py    applies deploy/motors.json to the mechanism motors
    ├── deploy/                files copied to the robot as-is (e.g. auto paths, lookup tables)
    │   └── motors.json        gains, limits, inversion... for every non-drivetrain motor
    ├── logs/                  .hoot logs from sim runs (gitignored)
    ├── ctre_sim/              Phoenix simulated-device state (gitignored)
    └── simgui*.json, networktables.json   sim GUI layout / NT state (from the sim GUI)
```

### What each file is for

**`robot.py`**: the robot itself. Keep this file thin: it only calls into `RobotContainer`. Lifecycle functions are `snake_case` in 2027 (`teleop_start`, `robot_periodic`, ...), and there is no `robotInit()`; set things up in `__init__`.

**`robotContainer.py`**: where the robot is "assembled". Look here to find:
- which subsystems exist (`initSubsystems`)
- which controller is which (`initControls`)
- what every button does (`configureButtonBindings`)
- how stick input turns into a drive request (`updateDriveInputs`, `_fieldCentricRequest`)
- speed modes (`setDriveScalar`)

**`constants.py`**: numbers that describe *our robot's wiring and setup*: controller ports, which CAN bus is for what, CAN IDs, driver input tuning, and the tuning on/off switch. When a mechanism needs a constant, add a class here (see `Boiler`).

**`robotPhysicalConstants.py`**: everything about how the swerve modules behave:
- motor models (`DCMotor.kraken_x60_foc`, etc. from WPILib)
- gear ratios, wheel radius, coupling ratio, robot mass
- **hand-tuned** drive and steer gains (kP, kI, kD, kS, kV)
- **calculated** kA from inertia (used for acceleration feedforward, e.g. path following)
- current limits, and the theoretical top speed

**`generated/tuner_constants.py`**: originally made by CTRE's Tuner X swerve generator. It holds things that are specific to each module: CAN IDs, CANcoder offsets, inversions, module positions. It reads gains and ratios from `robotPhysicalConstants.py`, and `TunerConstants.create_drivetrain()` builds the drivetrain. **Re-run the Tuner X generator whenever modules are swapped or rebuilt**, and copy the IDs, offsets and inversions in.

**`subsystems/krakenDriveSubsystem.py`**: `CommandSwerveDrivetrain` wraps Phoenix 6's `SwerveDrivetrain` so it works as a command-based `Subsystem`. It provides:
- `apply_request(lambda: request)`: a command that keeps sending a swerve request (drive, brake, point wheels...)
- alliance-based field orientation: "forward" is always away from the driver, whichever alliance we're on (see [Field coordinates](#field-coordinates))
- a simulation thread that updates the simulated motors every 5 ms

**`driverInput.py`**: `DriveInputFilter`. See [Driver input pipeline](#driver-input-pipeline).

**`driveTelemetry.py`**: publishes pose, velocities, module states, a Field2d and per-module Mechanism2d drawings, and writes them to the `.hoot` log.

**`tuning/tunable.py`**: see [Tuning PID from the dashboard](#tuning-pid-from-the-dashboard).

**`deploy/motors.json` + `tuning/motorConfigs.py`**: see [Mechanism motor settings](#mechanism-motor-settings-motorsjson).

**`subsystems/boilerSubsystem.py` + `commands/boilerCommand.py`**: templates ("boilerplate"). The motor config, control-request reuse and command structure in them are the patterns to follow.

---

## Controls

Controllers are SDL gamepads (`CommandGamepad`). In 2027, face buttons are named by **position**, not letter: `face_down` is A on an Xbox controller, `face_right` is B, `face_left` is X, and `face_up` is Y.

### Driver (port 0)

| Input | Action |
|---|---|
| Left stick | Drive (field-relative: up = away from you) |
| Right stick X | Rotate |
| Left bumper (hold) | Slow mode: 10% speed |
| Left trigger (hold) | Fast mode: 100% speed |
| *(neither)* | Normal mode: 50% speed |
| `face_down` / A (hold) | X-lock the wheels (brake) |
| `face_right` / B (hold) | Point all wheels in the left stick's direction |
| `face_left` / X (press) | Reset field-centric heading: "the way I'm facing is now forward" |

If both bumper and trigger are held, slow mode wins.

### Operator (port 1)

| Input | Action |
|---|---|
| `face_down` / A (hold) | Run the Boiler template command |

---

## Driver input pipeline

`driverInput.py` → `DriveInputFilter.calculate()`, called every loop from `teleop_periodic`. It turns raw stick values into the velocities sent to the swerve, in 4 steps:

1. **Radial deadband.** Ignore small stick movements. The deadband is applied to the left stick's *distance from center*, not to X and Y separately. (A per-axis deadband snaps slightly-diagonal pushes onto straight lines, which feels "sticky".) The output is rescaled so it starts from 0 right at the deadband edge, with no jump. The gamepad's built-in per-axis deadband is turned off for the drive sticks in `initControls()` so it doesn't stack.
2. **Response curve.** `magnitude ** exponent`. With 3 (cubic), half stick gives about 1/8 speed, so it's easy to make small, precise movements, but full stick is still full speed. The direction is never changed, only the magnitude.
3. **Scale to speed.** Multiply by top speed × speed mode (10% / 50% / 100%). Rotation is full rate at 50% mode and above.
4. **Acceleration limit.** The velocity command can only change by `maxAccel × dt` per loop. Translation is limited as a 2D vector, so a sudden reversal or direction change is smoothed too, not just speeding up. This also smooths speed-mode changes and makes the robot less likely to tip or slip.

All tuning lives in `constants.py`:

```python
class DriverInput:
    deadband: float = 0.08            # stick deadband (0 to 1)
    translationExponent: float = 3.0  # 1 = linear, 2 = squared, 3 = cubic
    rotationExponent: float = 1.0
    maxLinearAccel: float = 8.0       # m/s^2   higher = snappier, lower = smoother
    maxAngularAccel: float = 12.0     # rad/s^2
```

Two tiny deadbands (`_OUTPUT_DEADBAND` in `robotContainer.py`) also sit on the swerve request itself. They aren't the driver deadband; they only make sure a released stick sends exactly zero so the wheels hold their angle.

---

## Tuning PID from the dashboard

Instead of edit → redeploy → wait for reboot, gains can be changed live from **Elastic** (or any NetworkTables dashboard), and they're applied **each time the robot is enabled**.

### Workflow

1. Robot **disabled**. In Elastic, open the `Tuning` table, e.g. `/Tuning/Swerve/Drive/kP`. Add each value as a **Text Display** widget, which you can type into. A Number Slider works too.
2. Type new values. Nothing changes on the robot yet.
3. **Enable** (any mode). Every gain that changed is sent to its motors, and the console prints e.g. `[Tuning] Swerve/Drive: kP 10 -> 20`.
4. Drive / test. To change again, disable, edit, enable.
5. When a value is good, **copy it into the code** (`robotPhysicalConstants.py` for swerve). Dashboard values are *not* saved: when robot code restarts, the code values are published again.

Currently tunable: `/Tuning/Swerve/Drive/{kP,kI,kD,kS,kV,kA}` and `/Tuning/Swerve/Steer/{kP,kI,kD,kS,kV,kA}`.

**Turn tuning off for competition:** set `Tuning.enabled = False` in `constants.py`. Then nothing is published and code values are always used.

### Making other things tunable

**PID gains** for Phoenix 6 motors using Slot 0. Mechanism motors normally get their gains from [motors.json](#mechanism-motor-settings-motorsjson), so use one or the other for a motor, not both:

```python
from phoenix6 import configs
from tuning.tunable import TunableSlot0Gains

class ElevatorSubsystem(commands2.Subsystem):
    def __init__(self):
        super().__init__()
        self.leader = TalonFX(...)
        self.follower = TalonFX(...)

        # Default gains from code; shows up as /Tuning/Elevator/kP, kI, ... kG
        self.gains = TunableSlot0Gains(
            "Elevator",
            defaults=configs.Slot0Configs().with_k_p(2.0).with_k_g(0.3),
            motors=[self.leader, self.follower],
            includeKG=True,   # gravity feedforward, for elevators/arms
        )
```

That's it. It registers itself, and `robot.py` already calls `tunable.applyAll()` on enable. Only Slot 0 is written; current limits, inversion, etc. are left alone.

**Any other number** (an acceleration limit, a setpoint, a shooter speed):

```python
from tuning.tunable import TunableNumber

# Option A: get a callback on enable when it changes
self.maxAccel = TunableNumber(
    "Drive/MaxAccel", 8.0,
    onChange=lambda v: setattr(self.driveInput, "maxLinearAccel", v),
)

# Option B: just read it whenever you need it
self.shooterRPM = TunableNumber("Shooter/RPM", 3000)
rpm = self.shooterRPM.get()
```

Option B takes effect immediately, even while enabled, so only use it for values that are safe to change mid-motion.

---

## Mechanism motor settings (motors.json)

Every motor that **isn't** part of the drivetrain gets its settings from [`src/deploy/motors.json`](src/deploy/motors.json). The file is read when the robot code starts and **again on every enable**, so you can tune by editing it on the robot. (Swerve gains are tuned from the [dashboard](#tuning-pid-from-the-dashboard) instead.)

### Tuning on the robot

1. **Disable** the robot and connect to its network.
2. Open the file on the robot:
   ```bash
   ssh systemcore@10.13.29.2
   ```
   ```bash
   nano /home/systemcore/py/deploy/motors.json
   ```
   Edit, then save with Ctrl+O, Enter. You can leave `nano` open between tries.
3. **Enable.** The console prints what changed, e.g. `[Motors] Elevator (can_s1 ID 21): kP 2.0 -> 3.5`.
4. When you're happy, **copy the file back to your computer and commit it** (run from the repo root on your computer):
   ```bash
   scp systemcore@10.13.29.2:/home/systemcore/py/deploy/motors.json src/deploy/motors.json
   ```

> ⚠️ **Deploying replaces the file on the robot with the one on your computer.** Do step 4 before anyone deploys, or your tuning is lost.

### Fields

Every field is required, and names are case-sensitive (`kP`, not `kp`).

| Field | Meaning |
|---|---|
| `canbus`, `canid` | Which motor this is, e.g. `"can_s1"`, `20`. Must match the IDs in `constants.py`; changing them here doesn't move the motor to another ID |
| `name` | A label for people and console messages. It does **not** rename the device |
| `kP`, `kI`, `kD` | Feedback gains (Slot 0) |
| `kS`, `kV`, `kA` | Feedforward: friction, velocity, acceleration |
| `kG`, `gravityType` | Gravity feedforward: `"elevator"` (constant) or `"arm"` (changes with angle; position 0 must be horizontal) |
| `inverted` | `false` = counter-clockwise positive, `true` = clockwise positive |
| `neutralMode` | `"brake"` or `"coast"` |
| `gearRatio` | Motor rotations per mechanism rotation. Positions, velocities and gains are then in *mechanism* rotations |
| `startPosition` | Where the mechanism is when the robot code starts, in mechanism rotations, or `null` to leave the position alone. Must be `null` with a CANcoder |
| `cancoder` | `null`, or the [CANcoder settings](#zeroing-and-cancoders) |
| `statorCurrentLimit` | A. Limits torque and heat |
| `supplyCurrentLimit` | A. Limits battery draw. Above 40, Phoenix lowers it to 40 A after 1 s to protect breakers |
| `forwardSoftLimit`, `reverseSoftLimit` | Mechanism rotations the motor won't drive past, or `null` for off. Only useful once the position has been zeroed |
| `motionMagicVelocity`, `motionMagicAcceleration`, `motionMagicJerk` | Motion Magic limits (rot/s, rot/s², rot/s³). Ignored unless the code uses a Motion Magic request |

The units of the gains depend on the control request in the code: volts for `PositionVoltage` / `VelocityVoltage`, amps for the `...TorqueCurrentFOC` ones.

### Zeroing and CANcoders

A motor on its own doesn't know where the mechanism is when it powers up. There are two ways to tell it:

**1. No CANcoder: `startPosition`.** Always start the mechanism in the same place (e.g. the elevator resting at the bottom = `0.0`). It's set **once, when the robot code starts**, not on every enable, because the mechanism has moved by then. So put the mechanism back at its start before restarting the robot code.

**2. With a CANcoder: `offset`.** The CANcoder knows the real angle at power-up, so the mechanism can start anywhere. Best for arms and turrets. Set `startPosition` to `null` and fill in `cancoder`:

```json
    "startPosition": null,
    "cancoder": {
      "canid": 22,
      "inverted": false,
      "offset": 0.0,
      "gearRatio": 1.0,
      "discontinuityPoint": 0.5
    },
```

| Field | Meaning |
|---|---|
| `canid` | The CANcoder's ID. It must be on the **same CAN bus** as the motor |
| `inverted` | `false` = counter-clockwise positive, seen from the LED side. Must count the **same way** as the motor |
| `offset` | Added to the reading, in CANcoder rotations (-1 to 1) |
| `gearRatio` | CANcoder rotations per mechanism rotation. Usually 1 (mounted on the mechanism's shaft) |
| `discontinuityPoint` | Where the angle wraps: 0.5 gives -0.5 to 0.5, 1 gives 0 to 1. Put it in the middle of the range the mechanism can't reach |

To find `offset`: set it to 0 and enable once, then disable and hold the mechanism at its zero position. Read the CANcoder's absolute position in Tuner X and enter the **negative** of it.

The motor's own `gearRatio` stays the full ratio from motor to mechanism. This uses Phoenix's FusedCANcoder mode, which needs a Pro license on the motor. Without one, it falls back to using the CANcoder alone.

**Be careful with `inverted`, `gearRatio` and the CANcoder settings.** They change what the motor's position means, so check the position (and re-zero, or restart the robot code at the start position) before using position control again.

### If there's a mistake in the file

The robot code keeps running. The problem is printed to the console and shown as an alert on the dashboard:

- **On an enable:** the motor keeps its last good settings.
- **At startup:** there are no good settings yet, so that motor is locked at zero output. Fix the file and re-enable to unlock it.

---

## Swerve configuration

| What | Where |
|---|---|
| Drive/steer kP, kI, kD, kS, kV | `robotPhysicalConstants.py` (hand-tuned) |
| Drive/steer kA | `robotPhysicalConstants.py` (calculated from mass/inertia) |
| Current limits, slip current | `robotPhysicalConstants.py` |
| Gear ratios, wheel radius, coupling ratio, top speed | `robotPhysicalConstants.py` |
| CAN IDs, CANcoder offsets, inversions, module positions | `generated/tuner_constants.py` |
| Max rotation rate, speed modes | `robotContainer.py` |
| Driver feel (deadband, curve, accel limits) | `constants.py` → `DriverInput` |

### Gain units

The units are different for drive and steer, because they use different control modes:

| | Control output | Gain units | Gains act on |
|---|---|---|---|
| **Drive** | `TORQUE_CURRENT_FOC` | **amps** | drive motor rotor rotations (before the gear ratio) |
| **Steer** | `VOLTAGE` | **volts** | module (azimuth) rotations (after the gear ratio) |

So drive kP = 10 means "10 A per 1 rot/s of velocity error", and steer kP = 50 means "50 V per 1 rotation of the module's angle error".

### Field coordinates

2027 changed the field coordinate system:

- The origin (0, 0) is the **center of the field**. It used to be the blue alliance's right corner.
- **+X points toward the blue alliance wall**, and +Y is to the left when facing +X.
- So a robot facing away from its driver has a heading of **0° on red** and **180° on blue**, the opposite of 2026.

`CommandSwerveDrivetrain.periodic()` handles this for driving by passing the alliance to `set_operator_forward_direction(alliance)`. Any pose you write by hand (auto starting poses, scoring positions, vision) has to use the new system. 2026 pose numbers won't work.

### Slip current

`driveSlipCurrent` is the max stator current **per drive motor** (not the whole drivetrain) before the wheel slips. Phoenix uses it as each drive motor's stator limit *and* torque-current limit, so it overrides any drive stator limit. It's currently 30 A, which caps acceleration to roughly 3.3 m/s². Measure the real value: push against a wall and raise the current until the wheels spin.

---

## CAN bus layout

SystemCore has 5 built-in CAN-FD buses, `can_s0` to `can_s4`. They're set in `constants.py` → `CANBuses`.

| Bus | Used for |
|---|---|
| `can_s0` | Drivetrain: swerve motors, CANcoders, Pigeon 2 |
| `can_s1` | Mechanisms |
| `can_s2` to `can_s4` | Spare |

Phoenix 6 devices must be given a `CANBus` object, never a string:

```python
from phoenix6 import CANBus
from constants import CANBuses

motor = TalonFX(20, CANBus(CANBuses.mechanisms))
```

---

## Telemetry and logging

`driveTelemetry.py` publishes to NetworkTables every loop:

| Topic | What |
|---|---|
| `/DriveState/Pose`, `Velocity`, `ModuleVelocities`, `ModuleTargets`, `ModulePositions` | Struct topics: open in AdvantageScope or Elastic |
| `/DriveState/OdometryFrequency` | Should read about 250 Hz |
| `/Pose/robotPose` | Field2d: shows the robot on a field widget |
| `Module 0` to `Module 3` | Mechanism2d: an arrow per module showing angle and speed |

Phoenix's `SignalLogger` also records every Phoenix device signal plus the drive state to a `.hoot` log (`src/logs/` in sim). Convert it with Phoenix Tuner X or AdvantageScope.

In 2027, `SmartDashboard` is replaced by the `telemetry` package: `telemetry.log("name", value)`.

---

## Adding a new mechanism

1. **Constants:** add a class to `constants.py` with the CAN bus, IDs and setpoints (copy `Boiler`), and add an entry with the same bus and ID to [`deploy/motors.json`](#mechanism-motor-settings-motorsjson) (copy the Boiler entry).
2. **Subsystem:** copy `subsystems/boilerSubsystem.py` → `subsystems/elevatorSubsystem.py`, and rename the class. Keep these patterns from the template:
   - Always pass `CANBus(...)` to device constructors.
   - Call `motorConfigs.register(motor)` for each motor in `__init__`. It applies the motor's settings from `motors.json`, so the motor never runs with leftover settings.
   - If a motor needs a setting that isn't in the file (e.g. continuous wrap), pass a base config made with `freshConfig(configs.TalonFXConfiguration)`, **never** plain `configs.TalonFXConfiguration()`. A bug in Phoenix 6 27.0.0b1 makes plain configs share their contents, so one motor's settings leak into others and can make a motor run away.
   - Create control requests (`DutyCycleOut`, `PositionVoltage`, ...) **once** in `__init__` and reuse them with `.with_*()`; don't create new ones every loop.
   - Don't also use `TunableSlot0Gains` on these motors: both would write the same gains.
3. **Command:** either copy `commands/boilerCommand.py`, or for simple actions use a command factory on the subsystem (see `BoilerSubsystem.runCommand()`, which uses `self.start_end(...)`).
4. **Create and bind it** in `robotContainer.py`: add it in `initSubsystems()`, bind a button in `configureButtonBindings()`.
5. **Test in sim:** `python -m robotpy sim` from `src/`.

Command lifecycle (all `snake_case`): `initialize()` runs once at start, `execute()` every 20 ms, `is_finished()` returns True to stop, and `end(interrupted)` runs once at the end. Always stop motors in `end()`.

To schedule a command from code use `commands2.CommandScheduler.get_instance().schedule(cmd)`. `cmd.schedule()` is deprecated in 2027.

---

## Keeping the loop fast

The robot loop has 20 ms. If it takes longer you'll see `Loop time of 0.02s overrun` in the console, and the robot reacts late. Lessons learned:

- **Don't run Python on Phoenix's 250 Hz odometry thread.** `drivetrain.register_telemetry(callback)` does exactly that, and because Python can only run one thread at a time (the GIL), it fights with the main loop and causes overruns. This is why telemetry is published from `robot_periodic` instead.
- **`gc.freeze()` after startup** (end of `MyRobot.__init__`). Everything created during startup is excluded from garbage collection, so collections later are small and don't pause the loop.
- **Avoid allocating in the loop:** reuse control requests (`.with_*()` modifies in place), and read values from `drivetrain.get_state()` into a local once instead of repeatedly.
- **Don't block:** no `time.sleep()`, no waiting on CAN in `periodic()`. Config `apply()` calls belong in `__init__` (or, for tuning, the enable transition).
- One or two overruns at **startup** or on the first enable after changing tuned gains are normal.

---

## 2027 gotchas

RobotPy 2027 has a lot of breaking changes, and most examples online are for 2024–2026. When in doubt, check the installed library instead of guessing:

```bash
python -c "import wpilib; help(wpilib.Gamepad)"
python -c "from phoenix6 import swerve; print(dir(swerve.SwerveDrivetrain))"
```

| Old (2026) | New (2027) |
|---|---|
| `robotInit()` | Use `__init__` |
| `teleopInit()` / `teleopExit()` (and the other modes) | `teleop_start()` / `teleop_end()` |
| `testInit()` / test mode | `utility_start()` / Utility mode |
| Field origin in the blue corner, +X toward red | Origin at field center, +X toward **blue** |
| `camelCase` methods (`teleopPeriodic`, `getLeftX`) | `snake_case` (`teleop_periodic`, `get_left_x`) |
| `DriverStation.getAlliance()` | `MatchState.get_alliance()`; enabled/mode checks are on `RobotState` |
| `SmartDashboard.putData(...)` | `telemetry.log(...)` |
| `XboxController` A/B/X/Y | `Gamepad` / `CommandGamepad` `face_down/right/left/up` |
| `motor.set()` / `stopMotor()` (WPILib motors) | `set_throttle()` / `set_throttle(0)` (Phoenix motors still have `stop_motor()`) |
| Timestamps in microseconds | **Nanoseconds** (`RobotController.get_time()`, NT `now()`) |
| `ChassisSpeeds`, `SwerveModuleState` | `ChassisVelocities`, `SwerveModuleVelocity` |
| Phoenix `TalonFX(1, "canivore")` | `TalonFX(1, CANBus("name"))` or `CANBus(CANPort.CAN_S0)` |

[CLAUDE.md](CLAUDE.md) has a longer list.

---

## Still to do this season

- [ ] Re-run the Tuner X swerve generator for the MK5n: CAN IDs, CANcoder offsets, steer/encoder inversions and the coupling ratio in `generated/tuner_constants.py` are still from the 2026 MK4i robot (the coupling ratio is an estimate).
- [ ] Retune drive and steer gains on the new modules (especially steer, now a Kraken X44).
- [ ] Measure slip current, robot mass and wheel radius; update `robotPhysicalConstants.py`.
- [ ] Find the Kraken X44 rotor inertia and the MK5n steering inertia (placeholders now; only affects steer kA).
- [ ] Autonomous: PathPlannerLib isn't released for 2027 yet, so `getAutonomousCommand()` returns `None`.
- [ ] Vision: add Limelight pose estimates back via `drivetrain.add_vision_measurement(...)`.
- [ ] Replace the Boiler template with real mechanisms.
- [ ] Set `Tuning.enabled = False` before competition (this only affects dashboard tuning, not `motors.json`).

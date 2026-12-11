# Architecture

Manual dependency injection: every class gets what it needs through its constructor.
`RobotContainer` is the only place the robot is assembled.

```
RobotContainer            composition root: picks hardware for the mode, builds subsystems, binds buttons
  di/                     how the robot is put together
    RobotHardware         interface: creates IO objects
      RealHardware        Krakens + CANcoders (+ Pigeon when fitted)
      SimHardware         physics sim
      ReplayHardware      empty IO, AdvantageKit fills it from the log
    DriveContainer        builds Drive and its parts, the same way for every mode
    TunerModules          the only reader of generated/TunerConstants
  hardware/phoenix/       Phoenix plumbing: config, odometry thread, once-per-loop signal refresh
  subsystems/drive/
    Drive                 facade: commands only talk to this
    Module                one swerve module
    io/                   ModuleIO / GyroIO and their implementations
    heading/              HeadingSource strategies: EncoderHeading, GyroHeading, FallbackHeading
    odometry/             SwerveOdometry: pose from wheel samples + heading (unit tested)
  commands/               one class per action: JoystickDrive, ResetHeading, DriveSysId ...
  input/                  joystick math (unit tested)
  auto/                   PathPlanner setup
```

## Rules

1. **Hardware only behind an IO interface.** Anything that reads a sensor or drives a motor lives in
   `io/`. Logged inputs are the only way data enters the robot code, which is what makes log replay
   work.
2. **No globals in subsystems.** No `getInstance()`, and no reading `TunerConstants` or `Constants`
   outside `RobotContainer` and `di/`. Pass values in through the constructor.
3. **Swap behavior with a strategy, not an `if`.** New heading source? Add a `HeadingSource`. New
   hardware? Add a `RobotHardware`. `Drive` doesn't change.
4. **Plain logic goes in plain classes** with a test in `src/test`.

## Adding a gyro later

Set `Constants.HAS_GYRO = true`. `DriveContainer` then uses
`FallbackHeading(GyroHeading(gyro), EncoderHeading())`. The gyro comes from
`RobotHardware.createGyroIO()`, so a T265 is just another `GyroIO` returned there.

## Log replay

Every run writes a `.wpilog` (`/U/logs` on the robot, `logs/` in sim). Replay feeds a log's
inputs back through the current code and logs the new outputs under `ReplayOutputs/`.

```
tools/replay/check_replay.sh                 # sim -> scripted drive -> replay -> compare (≈15 s)
tools/replay/check_replay.sh path/to.wpilog  # replay any log (e.g. from the robot) and compare
```

PASS means the replayed outputs equal the original ones, value for value. A FAIL after a code change
is expected: it shows exactly which outputs your change affected. Replay by hand with
`ROBOT_SIM_MODE=REPLAY AKIT_LOG_PATH=<log>`.

If replay ever differs on unchanged code, something read data that didn't come through an IO
interface (rule 1 above).

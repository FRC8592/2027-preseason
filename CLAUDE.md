# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

FRC Team 8592 (`github.com/FRC8592/2027-preseason`) robot code. It is the team's 2026 "REBUILT" competition
codebase (turret + flywheel shooter, indexer, intake, swerve, 3-camera AprilTag vision) carried into the
**WPILib 2027 alpha** toolchain as a preseason migration project. `README.md` (setup, toolchain, migration
notes) and `CONTRIBUTING.md` (process) are the human-facing docs; this file is the orientation for agents.

The code here is a copy of `robot-production/` from `FRC8592/2026-Rebuilt`, made by the WPILib
"import 2025 project" flow. **Upstream is still the active competition repo**, so this port drifts behind
it and gets resynced; it currently corresponds to 2026-Rebuilt main at `e7fb2b7` (2026-12-12). See the
`resync-from-2026` skill in `.claude/skills/` before porting anything across.

Key platform facts that make this unlike most FRC repos:

- **WPILib `2027_alpha7`** (`.wpilib/wpilib_preferences.json`), GradleRIO `2027.0.0-alpha-8`, **Java 25**.
- Deploy target is **SystemCore**, not roboRIO (`deploy { targets { systemcore ... } }`).
- 2027 renamed almost every WPILib package: `edu.wpi.first.*` → `org.wpilib.*`. Commands are
  `org.wpilib.command2` (from the `CommandsV2` vendordep), `DriverStation` split into
  `org.wpilib.driverstation.{MatchState, RobotState, MatchType, Alliance, DriverStationErrors}`,
  `ChassisSpeeds` → `org.wpilib.math.kinematics.ChassisVelocities` (public `vx`/`vy`/`omega` fields),
  and `TimedRobot`'s `testInit/testPeriodic/testExit` are now `utilityInit/utilityPeriodic/utilityExit`.
  When migrating code or looking up APIs, assume 2026-and-earlier examples are wrong about package names.

## Build state: currently broken on purpose-in-progress

`./gradlew build` fails with 245 compile errors (javac stops at 100 by default -- add
`-Xmaxerrs 10000` via an init script to see them all). The cause is that `vendordeps/` contains **only**
`CommandsV2.json`, while the source imports five vendor libraries that have no vendordep installed:

| Missing package | Library |
| --- | --- |
| `com.ctre.phoenix6.*` | CTRE Phoenix 6 (swerve, TalonFX, CANcoder, Pigeon2, CANdle) |
| `com.revrobotics.*` | REVLib (SparkFlex/SparkMax) |
| `com.pathplanner.lib.*` | PathPlannerLib |
| `org.littletonrobotics.junction.*` | AdvantageKit |
| `org.photonvision.*` | PhotonLib |

Plus one in-WPILib move to resolve: `org.wpilib.vision.apriltag` (`AprilTagFieldLayout`, `AprilTagFields`)
does not exist in alpha7. The importer also leaves a harmless wart: `Scoring.java` and `Swerve.java`
import `org.wpilib.driverstation.Alliance` twice, because the rename table maps both `DriverStation` and
`DriverStation.Alliance` onto it. An identical repeated single-type import is legal Java (JLS 7.5.1), so
this is untidy, not a compile error.

`Constants.java` is **generated**, not checked in (see Conventions). `compileJava` depends on the
`generateCode` task, which compiles `src/generate/java` and runs it, and that part works on alpha7 today.
A missing `Constants` therefore means the generator failed, not the vendordeps.

Install vendordeps with `./gradlew vendordep --url=<json url>` (or `--url=` a file in the local WPILib
folder); 2027-alpha-compatible builds of these vendor libraries may not exist yet, which is the real
blocker. Don't assume a compile failure means you broke something — check whether it is one of the above.
`build/reports/problems/problems-report.html` holds the last build's full error list.

## Commands

```bash
./gradlew build                      # compile + test (what CI runs)
./gradlew test                       # JUnit 5 (blocked by the vendordep errors, see above)
./gradlew test --tests '*ClassName*' # single test class
./gradlew generateCode               # regenerate Constants.java from src/main/deploy/*.conf
./gradlew deploy                     # deploy to SystemCore for team 8592
./gradlew simulateJava               # sim with GUI + driver station (hidden task; not in `tasks` output)
./gradlew vendordep --url=<url>      # install a vendor library JSON
./gradlew Glass | SysId | OutlineViewer | DataLogTool | InstallAllTools
```

AdvantageKit log replay: set `AKIT_LOG_PATH` to a `.wpilog` and run `simulateJava`. Without that env var,
sim runs live (NT4 + local log); `Robot` only enters replay mode when `AKIT_LOG_PATH` is non-blank.

Note `includeDesktopSupport = false` in `build.gradle`, so desktop/unit-test JNI is limited.

CI fails for exactly this reason and no other: `.github/workflows/gradle.yml` runs `./gradlew build`
from the repo root in the `wpilib/systemcore-cross-ubuntu:2027-24.04` container, which is correct. Do not
copy CI config from the 2026 repo — its workflow runs from a `robot-production/` subdirectory that does
not exist here, and uses a roboRIO container that predates SystemCore and JDK 25.

## Architecture

`Main` → `Robot` (`LoggedRobot`, AdvantageKit) → `RobotContainer`.

**`Robot`** does more than a template robot class. Besides running the `CommandScheduler`, it configures
AdvantageKit receivers (real: WPILOG to USB + NT4; sim: WPILOG + NT4, or replay), and its
`disabledPeriodic` manually drives a lot of logic: it calls `Vision.periodic()` on all three cameras,
counts visible tags to drive the LED strip, pushes the DriverStation alliance into `Scoring`, and calls
`shooter.updatePID()` so PID values can be tuned from SmartDashboard while disabled. Match countdown
timers (`AutoTime`, `TelopTime`) are also published here. Beware: `Vision` extends `SubsystemBase`, so the
scheduler already calls its `periodic()`; the manual calls in `disabledPeriodic` double-invoke
`camera.getAllUnreadResults()`, which `Vision` itself documents as "MUST ONLY CALL ONCE PER LOOP".

**`RobotContainer`** owns construction and all bindings. Controller triggers are declared as named
`Trigger` fields (`INTAKE_RUN`, `ENABLE_TRACKING`, `SHOOT`, …) at the top of the class and wired in
`configureBindings()` — add new controls as a named field, not an inline `controller.x()` call.
`configureDefaults()` goes through a private `setDefaultCommand` guard that rejects any default command
whose interruption behavior is `kCancelIncoming`. `RobotContainer` also owns the intake, as two
state-machine subsystems: `subsystems/IntakeState/Extension` (`IN`/`OUT`/`STOP`) and `Rollers`, driven
through `setWantedState`/`setWantedStateCommand`. `SqueezeShootCommand` cycles the extension in and out
while the rollers run. These replaced the old `Intake` subsystem with upstream `#277`.

**`Scoring` is a composite subsystem**, not a leaf: it constructs and publicly exposes `turret`, `shooter`,
`indexer`, plus `leds`, and `RobotContainer.scoring` is public so `Robot` reaches through the
chain (`m_robotContainer.scoring.indexer.stopCommand()`). The intake is no longer part of `Scoring`. Its `periodic()` is the shooting brain: picks the
target pose by alliance + field region (`getTarget`), computes shoot-on-the-move flywheel RPM and
field-relative turret angle (`SOTM`, which numerically solves a projectile equation via scan + bisection in
`solveV0y`/`bisect`), and picks a shooter PID slot (0/1/2) by distance band (≤2 m, 2–4 m, >4 m).
Tracking is a toggle (`toggleTrackingCommand`), with `overrideTracking` as a manual fallback that holds
the turret and runs a fixed RPM.

The operator trim offsets live in the leaves, not here: `shooterSpeedOffset` and `shootSpeed(distance)`
belong to `Shooter`, `turretAngleOffset` and `canShoot()` to `Turret`, and `Scoring` keeps only one-line
delegating commands (`increaseRPMCommand`, `turretLeftCommand`, …) so `RobotContainer`'s bindings do not
have to know. That split landed with `#142`; follow it. When adding mechanism behavior, decide
deliberately whether it belongs in the leaf subsystem or in `Scoring`'s coordination.

**Swerve is two layers.** `CommandSwerveDrivetrain` extends CTRE's generated `TunerSwerveDrivetrain` and
handles sim threading, alliance perspective, vision measurements, and SysId routines; `TunerConstants` is
Tuner X generated (hardware IDs, gearing, gains pulled from `Constants.SWERVE`). `Swerve` is the
team-facing `SubsystemBase` wrapper on top: joystick shaping (`processJoystickInputs` — exponent curve +
`SmoothingFilter` moving average + snail/less-slow speed scaling), field- vs robot-relative requests,
heading lock/snap-to PID (plus `driveFacingFieldPoint`, which aims at `FIELD.BLUE_AIM_TARGET`, mirrored
for red), a "cut" that zeroes translation once stick magnitude reaches the dashboard `DRIVE PERCENTAGE`
(upstream `#280`), X-brake, and the **PathPlanner `AutoBuilder.configure(...)` call lives in its
constructor**. If `RobotConfig.fromGUISettings()` throws, the constructor `return`s early and AutoBuilder is
never configured — autos then fail silently.

**Vision → odometry is one `Vision` + one `OdometryUpdates` per camera** (back/right/left), constructed in
`RobotContainer`. `Vision` wraps PhotonLib (multi-tag first, lowest-ambiguity fallback) and optionally
PhotonVision sim via its second constructor. `OdometryUpdates` is the filter: while disabled it hard-sets
odometry to the vision pose; while enabled it accepts multi-tag poses unconditionally and single-tag poses
only under `VISION.MAX_ACCEPTABLE_AMBIGUITY` and inside `REJECT_SINGLE_TAG_POSE_ESTIMATE_RANGE`.

**Autonomous.** PathPlanner paths/autos live in `src/main/deploy/pathplanner/` (deployed as static files).
`AutoManager.prepare()` builds the `SendableChooser` via `AutoBuilder.buildAutoChooser()`, then adds
hand-built options (mirrored paths, a two-swipe sequence) inside try/catch blocks that report to the driver
station on failure. `getAutonomousCommand()` prepends a dashboard-configurable `Auto Delay` wait.
Two gotchas: `NamedCommands`/`EventTrigger` registration is **duplicated** — the live copy is inline in
`RobotContainer`'s constructor, while `AutoCommands.registerAll()` is a near-identical unused copy
(`// AutoCommands.registerAll(scoring)` is commented out), so edit the `RobotContainer` copy; and
`AutoManager` loads a path named `"HALF LEFT"` that does not exist under `deploy/pathplanner/paths`, so
those mirrored options always fall into their catch blocks.

### Conventions

- **Configuration lives in `src/main/deploy/*.conf`** (HOCON), not in Java. `config.conf` defines every
  key with its type and default; `prismarine.conf` (the robot) and `prismarine.sim.conf` override values.
  The `generateCode` Gradle task (`src/generate/java/.../ConfigGenerator`, its own source set) turns them
  into `frc.robot.Constants` before `compileJava`. **Do not edit or commit `Constants.java`**: it is
  gitignored and rebuilt. Values derived from other values go in the hand-written `CodeConstants`.
  The runtime side (schema, units, tunables, `PidGains`) is `frc.utils.stormconfig`; its `README.md` is the
  reference. CAN IDs, current limits, gains, field geometry, camera transforms and LED colors all live
  there, still grouped by subsystem (`Constants.SHOOTER.*` and so on).
- The generator wiring in `build.gradle` is the **one deliberate exception** to "never port build files
  from 2026": it came from upstream `#265` and is required for `Constants` to exist.
- **Log paths** are constants: every subsystem has `LOG_PATH = SHARED.LOG_FOLDER + "/<NAME>/"` and logs via
  `Logger.recordOutput(X.LOG_PATH + "key", value)`. Reuse that pattern rather than ad-hoc string literals.
  Per-motor signals are **not** written by hand: every motor is constructed with a name and the subsystem
  calls `motor.motorLogging(X.LOG_PATH)` in `periodic()`, which emits
  `<LOG_PATH><motorName>/{RPM,Rotations,Ticks,Voltage,Current}`.
- **Motor access goes through `helpers/TalonFXControl` and `helpers/SparkFlexControl`** — thin wrappers over
  Phoenix 6 / REVLib that bundle config, PID slots, soft limits, current limits, and `motorLogging()`.
  `Turret` used to be the exception, talking to `TalonFX` directly; as of `#142` it goes through
  `TalonFXControl` like everything else (which is why the wrapper has `setPositionControl`,
  `overrideBrakeDurNeutral`, `inverted` and `statorCurrentLimit`). Be aware `Turret.resetPos()` commands
  position 0 rather than zeroing the encoder — an upstream bug, reported but deliberately not patched here.
- `frc/robot/examples/` is **teaching reference code** for team members (TalonFX / SparkMax / SparkFlex
  patterns); nothing on the robot instantiates it. Don't wire it into the robot, and don't "fix" it to match
  production classes.
- `commands/proxies/` holds custom command wrappers with specific scheduler semantics —
  `MultiComposableCommand` (run a command without registering it as composed),
  `OverrideEverythingCommand` (cancel all, then schedule), `TimingSimulatedCommand` (replace with a wait in
  sim), `WaitUntilCommand`. Prefer these over re-deriving the behavior.
- Tunable values are published to SmartDashboard and read back each loop (`shooterV`, `SOTMdt`,
  `Wait Command Auto`, `Auto Delay`, PID keys via `updatePID()`, `DRIVE PERCENTAGE`/`CUT ENABLED`), and
  config values marked tunable are pushed through `TunableBackend.update()` each loop, so changing a
  `.conf` default is not always sufficient to change runtime behavior.

### Git conventions

Branches are named `<INITIALS>/<issue#>-<slug>` (e.g. `BS/215-add-contributing-and-templates`) and commit
subjects are `#<issue#> - <summary>`. PRs target `main` and need one approval from a software lead.
`CONTRIBUTING.md` is the source of truth for all of this.

**Issue numbers come from `FRC8592/2026-Rebuilt`**, not this repo — that is the team's tracker, and
this repo has no issues of its own. A bare `#215` therefore does not close anything from a PR here;
the closing keyword needs the full `Closes FRC8592/2026-Rebuilt#215` form.

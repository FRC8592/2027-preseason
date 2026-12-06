# Unit testing

A guide for Team 8592 software members. If you have never written a test before, start at the top
and read straight through -- it is shorter than it looks.

The two worked examples referenced throughout live in
[`src/test/java/frc/robot/helpers/`](../src/test/java/frc/robot/helpers):

- [`UtilsTest.java`](../src/test/java/frc/robot/helpers/UtilsTest.java) -- pure static math
- [`SmoothingFilterTest.java`](../src/test/java/frc/robot/helpers/SmoothingFilterTest.java) -- a
  class that keeps state between calls

Read them. They are commented as teaching material, not just as tests.

## Why we bother

Robot time is the scarcest thing we have. Every minute spent discovering on the practice field that
a distance-to-RPM formula had a sign error is a minute not spent driving. A unit test runs that
formula on a laptop, in milliseconds, before the code ever reaches the robot.

The second reason matters more in week 6. Tests are what make it safe to change code at competition.
If you can rewrite a shot calculation on Friday night and a hundred tests still pass, you can ship
it. Without that, every change is a gamble you take with a match.

## What is worth testing

**Pure logic** -- code that takes numbers in and gives numbers out, with no hardware in the middle:

- math and physics: projectile solvers, interpolation and regression tables, moment-of-inertia math
- geometry and field math: pose mirroring, distance and angle to a target, field-region checks
- unit conversions -- feet/metres, rotations/ticks, RPM/rad·s⁻¹
- filters and signal shaping: moving averages, joystick curves, deadbands
- state machines: given this state and this input, what is the next state?
- **edge cases above all**: zero, negative numbers, exactly-on-the-boundary, empty lists, the value
  that makes you divide by zero

Boundaries are where bugs live. `isWithin` uses `<=`, not `<`; `Math.round` breaks ties toward
positive infinity, so `-2.5` rounds to `-2.0`. Both of those are tested in `UtilsTest` and neither
is obvious from reading the code.

## What is not worth testing

- whether a motor actually spins, or a sensor actually reads
- PID and feedforward gains -- those are tuned on the robot, and a test that asserts `kP == 0.4`
  just breaks every time somebody tunes it
- log key names, dashboard keys, CAN IDs
- anything that needs a real field, a real game piece, or a real battery

Those get checked in `./gradlew simulateJava` and on the robot. `CONTRIBUTING.md` covers that.

And: **do not chase a coverage number.** Nobody here is trying to get to 100%. The question to ask
is *"what must be right before this touches the robot?"* -- test that, and let the rest go. A
hundred tests that assert getters return what you just set are worse than five that check the shot
solver, because they take real time to maintain and catch nothing.

## Running the tests

```bash
./gradlew test                          # all tests
./gradlew test --tests '*UtilsTest*'    # one class, while you iterate
./gradlew build                         # compile + test, exactly what CI runs
```

Pass/fail prints straight to the console. The full report, including the failure message and stack
trace for anything red, lands at `build/reports/tests/test/index.html` -- open it in a browser.

Your IDE can also run a single test method: look for the green arrow in the gutter next to the
method name. That is the fastest loop while you are writing a test.

> [!IMPORTANT]
> `./gradlew test` cannot run yet. Gradle compiles `src/main/java` before it compiles the tests, and
> the main source set does not compile while the 2027 vendordep migration is unfinished -- see the
> migration notes in [`README.md`](../README.md). The tests here are written and verified; they will
> go green the moment the build does. Delete this note then.

## How we write them

**Layout.** The test tree mirrors the main tree. `src/main/java/frc/robot/helpers/Utils.java` is
tested by `src/test/java/frc/robot/helpers/UtilsTest.java` -- same package, class name plus `Test`.

**One behavior per test.** A test method should be able to fail for exactly one reason. When it goes
red, the method name alone should tell you what broke.

**Name the method like a sentence.** `clampReturnsMaxWhenValueIsAboveRange`, not `testClamp2`. You
will read these names in a CI log at 11pm; make them worth reading.

**Never compare doubles with `==`.** Declare a tolerance once and use it everywhere:

```java
private static final double DELTA = 1e-9;

assertEquals(3.14, Utils.roundTo(3.14159, 2), DELTA);
```

**Build fresh state for every test.** Anything with mutable fields gets constructed in a
`@BeforeEach` method, which JUnit runs before each test. Never share a mutable object across tests
through a `static` field -- the tests then pass or fail based on the order they happened to run in,
which is the worst kind of bug to chase.

```java
private SmoothingFilter filter;

@BeforeEach
void setUp() {
    filter = new SmoothingFilter(4, 4, 4);
}
```

**Use a table for repetitive cases.** Six near-identical test methods should be one
`@ParameterizedTest`. Each `@CsvSource` line becomes its own reported test case:

```java
@ParameterizedTest(name = "clamp({0}, {1}, {2}) == {3}")
@CsvSource({
        "  5.0, 0.0, 10.0,  5.0",
        " -5.0, 0.0, 10.0,  0.0",
        " 15.0, 0.0, 10.0, 10.0",
})
void clampHoldsValueInsideRange(double value, double min, double max, double expected) {
    assertEquals(expected, Utils.clamp(value, min, max), DELTA);
}
```

**Assert failures on purpose.** If a call is supposed to throw, say so -- `assertThrows` fails the
test when nothing is thrown:

```java
assertThrows(NullPointerException.class, () -> filter.smooth(null));
```

**Add a message inside loops.** `assertEquals(expected[i], actual, DELTA, "vx on loop " + i)` costs
one string and saves you from guessing which iteration failed.

**Prefer a property over a magic number where you can.** Instead of hard-coding what a mirrored pose
should be, assert that mirroring twice gets you back where you started. One such test covers every
input at once; `mirrorPoseTwiceRoundTripsToTheOriginalPose` is the example.

## A test records what the code does, not what you wish it did

This one trips people up, so it gets its own section.

Writing a test is the fastest way to find a bug -- which means you will find bugs. When you do:

1. Write the test so it **passes against today's behavior.**
2. Open an issue on [`FRC8592/2026-Rebuilt`](https://github.com/FRC8592/2026-Rebuilt/issues).
3. Say so in your PR description, and leave a comment in the test explaining what is wrong.

Do **not** quietly change robot behavior so your new test reads nicer. Somebody tuned that number
against a real robot, and the drive team is relying on it. Behavior changes are their own PR, with
their own review, and ideally their own time on the practice field.

Both example tests do exactly this:

- `clampWithInvertedBoundsReturnsMinArgument` pins down what happens when you pass the bounds
  backwards. It is not clearly correct; it is clearly *what happens*.
- `smoothingANullCommandThrows` records that `SmoothingFilter`'s null guard is dead code --
  `desiredSpeed.equals(null)` is always `false`, so the guard can never fire and the call throws
  instead.

## What we cannot test yet, and why

`Scoring.solveV0y` is the best unit-test target in this codebase. It is `static`, it is pure, it is
real physics -- a numeric solve of a projectile equation by scan and bisection -- and it is the kind
of code that is almost impossible to validate by watching a ball fly.

We cannot test it, because it lives inside `Scoring`, which `extends SubsystemBase` and pulls in
AdvantageKit, Phoenix 6, and `Swerve`. To call one pure function you have to drag the entire robot
onto the classpath.

That is the lesson, and it is the reason this guide leads with "pure logic":

> **Keep the math in a class that knows nothing about hardware. Keep the hardware in the subsystem.**

A subsystem should read sensors, write motors, and call into plain helper classes for every decision
it makes. Those helpers are trivially testable. When you add a new mechanism, that split is a choice
you get to make for free at the start, and an expensive refactor later.

Moving the shoot-on-the-move math out of `Scoring` is future work, not part of this change.

## Where this goes next

What is in the repo today is the cheapest and highest-value tier. Two more exist, in rough order of
when we should take them on:

**Tier 2 -- hardware simulation.** WPILib can stand up a fake HAL in a test, so you can drive a
simulated motor and assert on what it did. The shape of it:

- `assert HAL.initialize(500, 0);` to bring up the HAL, and a `@AfterEach close()` to tear devices
  back down
- `DriverStationSim.setEnabled(true)` plus `notifyNewData()` to enable the simulated robot -- then
  wait ~100 ms, because simulated actuators do not enable instantly, and ~20 ms after each control
  request before you assert
- Phoenix 6 devices expose `getSimState()`, so you can feed in a rotor position and supply voltage
- physics models like `FlywheelSim`, `DCMotorSim`, and `SingleJointedArmSim` turn voltage into
  motion so a test can watch a mechanism spin up
- `SimHooks.pauseTiming()` and `stepTiming()` make time deterministic, so a two-second wait takes no
  real time and never flakes

These are slower and fussier than Tier 1 tests, which is why they come second.

**Tier 3 -- commands and replay.** Scheduler-level tests (does this command group actually end?) and
AdvantageKit log replay: take yesterday's match log, feed it back through today's code on a laptop,
and check that the outputs still make sense. Replay is the closest thing we have to a regression
test for the whole robot. Start at [`docs.advantagekit.org`](https://docs.advantagekit.org/).

## Your first test

A good starting exercise, in order of difficulty:

1. Add a case to `UtilsTest` for a `clamp` input nobody thought of.
2. Test `Utils.roundTo` with a negative number of decimal places. Decide what *should* happen before
   you run it, then find out what does.
3. Pick a pure function elsewhere in the codebase, check that it can be tested without dragging in
   hardware, and test it. If it cannot, say so in your PR -- that is a useful finding too.

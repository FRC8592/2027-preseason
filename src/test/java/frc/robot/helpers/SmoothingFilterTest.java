package frc.robot.helpers;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Tests for {@link SmoothingFilter}.
 *
 * <p>
 * The second worked example for the team -- see {@code docs/TESTING.md}. Where {@code UtilsTest}
 * covers pure static math, this one covers a class that <em>remembers things between calls</em>.
 * Stateful code needs a different habit: build a brand new object for every test (see
 * {@link #setUp()}) so one test can never leave the filter in a state that breaks the next one.
 *
 * <p>
 * This filter is a moving average over the last N commanded velocities. Reading the code tells you
 * that; it does not tell you what the driver actually feels when the stick is slammed to full. The
 * tests below pin that down.
 */
class SmoothingFilterTest {
    private static final double DELTA = 1e-9;

    /** Window size used by most tests below -- big enough to watch the ramp, small enough to read. */
    private static final int WINDOW = 4;

    private SmoothingFilter filter;

    /**
     * {@code @BeforeEach} runs ahead of every single test method, so each test gets a filter with an
     * empty history. Never share a mutable object between tests through a {@code static} field: the
     * tests would then pass or fail depending on the order they happened to run in.
     */
    @BeforeEach
    void setUp() {
        filter = new SmoothingFilter(WINDOW, WINDOW, WINDOW);
    }

    /**
     * A window of 1 has nothing to average, so the filter is a pass-through. Worth testing because
     * it is the degenerate case someone will eventually configure by accident.
     */
    @Test
    void windowOfOneIsPassThrough() {
        SmoothingFilter passThrough = new SmoothingFilter(1, 1, 1);

        ChassisVelocities smoothed = passThrough.smooth(new ChassisVelocities(1.0, 2.0, 3.0));

        assertEquals(1.0, smoothed.vx, DELTA);
        assertEquals(2.0, smoothed.vy, DELTA);
        assertEquals(3.0, smoothed.omega, DELTA);
    }

    /**
     * The behavior that actually matters to a driver: the filter's history starts zero-filled, so a
     * step input ramps in over {@code WINDOW} loops rather than arriving immediately. With a window
     * of 4 and a constant command of 1.0 you get 0.25, 0.50, 0.75, 1.00.
     *
     * <p>
     * This is the single most valuable test in the file. The ramp is the whole purpose of the class
     * and it is nowhere stated in the code -- only a test can hold it still.
     */
    @Test
    void stepInputRampsUpOverTheWindowThenHolds() {
        double[] expected = {0.25, 0.50, 0.75, 1.00};

        for (int loop = 0; loop < expected.length; loop++) {
            ChassisVelocities smoothed = filter.smooth(new ChassisVelocities(1.0, 1.0, 1.0));

            // The message argument is worth the keystrokes in a loop: without it, a failure just
            // says "expected 0.5 but was 0.75" and you have to guess which iteration broke.
            assertEquals(expected[loop], smoothed.vx, DELTA, "vx on loop " + loop);
            assertEquals(expected[loop], smoothed.vy, DELTA, "vy on loop " + loop);
            assertEquals(expected[loop], smoothed.omega, DELTA, "omega on loop " + loop);
        }

        // Once the window is full the output stays at the commanded value.
        assertEquals(1.00, filter.smooth(new ChassisVelocities(1.0, 1.0, 1.0)).vx, DELTA);
    }

    /** Releasing the stick ramps back down the same way it ramped up. */
    @Test
    void releasingToZeroRampsBackDownOverTheWindow() {
        fillWindowWith(1.0);

        double[] expected = {0.75, 0.50, 0.25, 0.00};

        for (int loop = 0; loop < expected.length; loop++) {
            ChassisVelocities smoothed = filter.smooth(new ChassisVelocities(0.0, 0.0, 0.0));
            assertEquals(expected[loop], smoothed.vx, DELTA, "vx on loop " + loop);
        }
    }

    /**
     * Each axis gets its own window size, so each converges at its own rate. {@code smooth} advances
     * one shared counter per call and each axis indexes its own buffer with it, which is what makes
     * mixed sizes work at all -- so it is worth one test.
     */
    @Test
    void eachAxisUsesItsOwnWindowSize() {
        SmoothingFilter mixed = new SmoothingFilter(2, 4, 8);

        ChassisVelocities first = mixed.smooth(new ChassisVelocities(1.0, 1.0, 1.0));

        assertEquals(0.5, first.vx, DELTA); // 1 of 2 slots filled
        assertEquals(0.25, first.vy, DELTA); // 1 of 4
        assertEquals(0.125, first.omega, DELTA); // 1 of 8

        ChassisVelocities second = mixed.smooth(new ChassisVelocities(1.0, 1.0, 1.0));

        assertEquals(1.0, second.vx, DELTA); // the 2-slot window is already full
        assertEquals(0.5, second.vy, DELTA);
        assertEquals(0.25, second.omega, DELTA);
    }

    /**
     * The per-axis helpers are public, but only {@code smooth} advances the shared counter. Calling
     * {@code smoothX} on its own therefore overwrites the same slot every time and the filter never
     * progresses.
     *
     * <p>
     * This test does not say that behavior is <em>good</em> -- it says that is what the code does
     * today, so that anyone who calls {@code smoothX} directly finds out here instead of on the
     * practice field. Recording surprising behavior is a legitimate use of a test.
     */
    @Test
    void callingPerAxisHelpersDirectlyDoesNotAdvanceTheWindow() {
        assertEquals(0.25, filter.smoothX(1.0), DELTA);
        assertEquals(0.25, filter.smoothX(1.0), DELTA);
        assertEquals(0.25, filter.smoothX(1.0), DELTA);
    }

    /**
     * {@code smooth} looks like it guards against null, but {@code desiredSpeed.equals(null)} is
     * always {@code false} by the contract of {@link Object#equals} -- so the guard can never fire
     * and a null argument throws instead.
     *
     * <p>
     * {@code assertThrows} is how you pin down a failure: it fails the test if the call
     * <em>doesn't</em> throw. The dead guard is a real defect, but fixing robot behavior is not a
     * test's job -- it is filed upstream, and this test records today's truth in the meantime.
     */
    @Test
    void smoothingANullCommandThrows() {
        assertThrows(NullPointerException.class, () -> filter.smooth(null));
    }

    /**
     * Test helpers are fine and encouraged -- they keep the assertions in each test readable. Keep
     * them free of assertions of their own so a failure always points at a real test method.
     */
    private void fillWindowWith(double value) {
        for (int loop = 0; loop < WINDOW; loop++) {
            filter.smooth(new ChassisVelocities(value, value, value));
        }
    }
}

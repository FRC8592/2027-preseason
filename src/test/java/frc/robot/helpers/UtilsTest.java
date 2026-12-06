package frc.robot.helpers;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/**
 * Tests for {@link Utils}.
 *
 * <p>
 * This is one of the two worked examples for the team -- see {@code docs/TESTING.md}. {@code Utils}
 * is a good first target because every method is {@code static} and pure: give it the same inputs
 * and you always get the same output, with no motors, no sensors, and no robot involved. That is
 * exactly the kind of code unit tests are worth writing for.
 */
class UtilsTest {
    /**
     * Doubles are stored as approximations, so {@code 0.1 + 0.2} is not exactly {@code 0.3}. Never
     * compare them with {@code ==}; always allow a small error. Name the tolerance once and reuse
     * it so every assertion in the file agrees on what "close enough" means.
     */
    private static final double DELTA = 1e-9;

    // ---------------------------------------------------------------------------------------------
    // clamp(value, min, max)
    // ---------------------------------------------------------------------------------------------

    /**
     * When you want to check the same behavior against a table of inputs, write one
     * {@code @ParameterizedTest} instead of copy-pasting six {@code @Test} methods. Each
     * {@code @CsvSource} line becomes its own test case, and the test report names the failing line.
     */
    @ParameterizedTest(name = "clamp({0}, {1}, {2}) == {3}")
    @CsvSource({
            // value, min, max, expected
            "  5.0,  0.0, 10.0,  5.0", // already inside the range: unchanged
            "  0.0,  0.0, 10.0,  0.0", // exactly on the lower bound
            " 10.0,  0.0, 10.0, 10.0", // exactly on the upper bound
            " -5.0,  0.0, 10.0,  0.0", // below the range: pulled up to min
            " 15.0,  0.0, 10.0, 10.0", // above the range: pulled down to max
            " -3.5, -4.0, -1.0, -3.5", // negative ranges work the same way
    })
    void clampHoldsValueInsideRange(double value, double min, double max, double expected) {
        assertEquals(expected, Utils.clamp(value, min, max), DELTA);
    }

    /**
     * An edge case worth pinning down: nothing stops a caller from passing the bounds backwards.
     * {@code clamp} is written as {@code max(min(value, max), min)}, so when {@code min > max} the
     * {@code min} argument always wins. That is not obviously right or wrong -- but writing it down
     * means nobody has to re-derive it, and if someone rewrites {@code clamp} this test tells them
     * they changed behavior.
     */
    @Test
    void clampWithInvertedBoundsReturnsMinArgument() {
        assertEquals(10.0, Utils.clamp(5.0, 10.0, 0.0), DELTA);
    }

    // ---------------------------------------------------------------------------------------------
    // clamp(value, range) -- the symmetric overload
    // ---------------------------------------------------------------------------------------------

    @Test
    void clampToRangeLimitsBothDirections() {
        assertEquals(3.0, Utils.clamp(3.0, 5.0), DELTA); // inside
        assertEquals(5.0, Utils.clamp(7.0, 5.0), DELTA); // clipped at +range
        assertEquals(-5.0, Utils.clamp(-7.0, 5.0), DELTA); // clipped at -range
    }

    // ---------------------------------------------------------------------------------------------
    // roundTo
    // ---------------------------------------------------------------------------------------------

    @Test
    void roundToTrimsToRequestedDecimalPlaces() {
        assertEquals(3.14, Utils.roundTo(3.14159, 2), DELTA);
        assertEquals(3.1, Utils.roundTo(3.14159, 1), DELTA);
        assertEquals(4.0, Utils.roundTo(3.6, 0), DELTA);
    }

    /**
     * {@code roundTo} is built on {@link Math#round}, which breaks ties toward positive infinity.
     * So -2.5 rounds to -2.0, not to -3.0. Half-way cases are where rounding bugs hide, which makes
     * them worth a test of their own.
     */
    @Test
    void roundToBreaksTiesTowardPositiveInfinity() {
        assertEquals(3.0, Utils.roundTo(2.5, 0), DELTA);
        assertEquals(-2.0, Utils.roundTo(-2.5, 0), DELTA);
    }

    // ---------------------------------------------------------------------------------------------
    // isWithin
    // ---------------------------------------------------------------------------------------------

    @Test
    void isWithinAcceptsValuesInsideTolerance() {
        assertTrue(Utils.isWithin(5.05, 5.0, 0.1));
        assertTrue(Utils.isWithin(4.95, 5.0, 0.1)); // tolerance applies in both directions
    }

    @Test
    void isWithinRejectsValuesOutsideTolerance() {
        assertFalse(Utils.isWithin(5.2, 5.0, 0.1));
    }

    /**
     * The comparison is {@code <=}, so a value sitting exactly on the tolerance counts as "within".
     * Boundaries like this are the single most common source of off-by-one and off-by-epsilon bugs,
     * and they cost nothing to test.
     */
    @Test
    void isWithinIsInclusiveAtTheTolerance() {
        assertTrue(Utils.isWithin(5.1, 5.0, 0.1));
    }

    // ---------------------------------------------------------------------------------------------
    // mirrorPose
    // ---------------------------------------------------------------------------------------------

    @Test
    void mirrorPoseWithoutFlipReturnsTheSamePose() {
        Pose2d pose = new Pose2d(3.0, 4.0, Rotation2d.fromDegrees(30));

        // assertSame checks identity ("the very same object"), not just equality. That is the right
        // assertion here, because the method is documented to hand the pose straight back.
        assertSame(pose, Utils.mirrorPose(pose, false));
    }

    @Test
    void mirrorPoseWithFlipReflectsAcrossTheFieldCenterline() {
        Pose2d mirrored = Utils.mirrorPose(new Pose2d(3.0, 4.0, Rotation2d.fromDegrees(30)), true);

        // X is measured back from the red wall; Y and the field's Y axis are untouched.
        assertEquals(16.542 - 3.0, mirrored.getX(), DELTA);
        assertEquals(4.0, mirrored.getY(), DELTA);
        assertEquals(150.0, mirrored.getRotation().getDegrees(), DELTA);
    }

    /**
     * A <em>property</em> test: rather than hard-coding one expected answer, assert something that
     * must be true for every input. Mirroring a pose twice has to land you back where you started.
     * One test like this catches sign errors across the whole method, including the angle wrapping
     * that {@link Rotation2d} does for you.
     */
    @Test
    void mirrorPoseTwiceRoundTripsToTheOriginalPose() {
        Pose2d original = new Pose2d(3.0, 4.0, Rotation2d.fromDegrees(-30));

        Pose2d roundTripped = Utils.mirrorPose(Utils.mirrorPose(original, true), true);

        assertEquals(original.getX(), roundTripped.getX(), DELTA);
        assertEquals(original.getY(), roundTripped.getY(), DELTA);
        assertEquals(original.getRotation().getRadians(), roundTripped.getRotation().getRadians(),
                DELTA);
    }

    // ---------------------------------------------------------------------------------------------
    // getMOIForRoller
    // ---------------------------------------------------------------------------------------------

    @Test
    void getMOIForRollerUsesTheSolidCylinderFormula() {
        // I = (m * r^2) / 2 for a solid cylinder spinning about its own axis.
        assertEquals(0.0025, Utils.getMOIForRoller(2.0, 0.05), DELTA);
        assertEquals(0.0, Utils.getMOIForRoller(0.0, 0.05), DELTA);
    }
}

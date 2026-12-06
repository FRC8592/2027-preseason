/* (C)2026 */
package frc.robot.subsystems;

import frc.robot.Constants.CONVERSIONS;
import frc.robot.Constants.MEASUREMENTS;
import frc.robot.Constants.SCORING;
import frc.robot.subsystems.swerve.Swerve;
import java.util.function.DoubleUnaryOperator;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.Pair;
import org.wpilib.smartdashboard.SmartDashboard;

public class Scoring extends SubsystemBase {
    Swerve swerve; // Passed into the constructor so that we can get the current robot pose for
    // tracking
    public Turret turret;
    public Shooter shooter;
    public Indexer indexer;
    public Intake intake;
    public LEDs leds;

    private boolean trackingTarget = false;
    private boolean overrideTracking = false;
    private double kFactor = 0.925;
    private double kAdjustment = 0.73;
    private boolean targetIsHub;
    private Alliance alliance;
    private double velocityFilter = 0.2;
    private double distance = 0;
    double filterVelX = 0;
    double filterVelY = 0;

    /**
     * Scoring subsystem. Controls collecting and shooting.
     *
     * @param swerve Newton swerve drive object
     */
    public Scoring(Swerve swerve, LEDs leds) {
        this.swerve = swerve;
        this.leds = leds;

        turret = new Turret();
        shooter = new Shooter();
        intake = new Intake();
        indexer = new Indexer();

        SmartDashboard.putNumber("shooterV", 0.0);
        SmartDashboard.putNumber("SOTMdt", 0.2);

        SmartDashboard.putBoolean("Indexer Running", false);
        SmartDashboard.putBoolean("Can shoot", false);
    }

    public void setAlliance(Alliance alliance) {
        this.alliance = alliance;
    }

    /**
     * Sets the target based on the robot's position on the field
     *
     * @param currentRobotPose the robot's current position
     * @return the current target's Pose2d
     */
    public Pose2d getTarget(Pose2d currentRobotPose) {
        Pose2d targetPose = new Pose2d(0, 0, new Rotation2d(0));

        Logger.recordOutput(SCORING.LOG_PATH + "Alliance", alliance);

        if (alliance == Alliance.BLUE) {
            // if we're in our alliance zone
            if (currentRobotPose.getX() < ((MEASUREMENTS.FIELD_X_METERS * 0.25) + 0.5)) {
                targetPose = SCORING.BLUE_HUB_POSE;
                targetIsHub = true;
            }
            // if we're in the bottom half of the field
            else if (currentRobotPose.getY() < MEASUREMENTS.FIELD_Y_METERS / 2.0) {
                targetPose = SCORING.BLUE_PASSING_LOW_POSE;
                targetIsHub = false;
            } else {
                targetPose = SCORING.BLUE_PASSING_HIGH_POSE;
                targetIsHub = false;
            }
        } else { // if alliance == Alliance.RED
            // if we're in our alliance zone
            if (currentRobotPose.getX() > ((MEASUREMENTS.FIELD_X_METERS * 0.75) - 0.5)) {
                targetPose = SCORING.RED_HUB_POSE;
                targetIsHub = true;
            }
            // if we're in the bottom half of the field
            else if (currentRobotPose.getY() < MEASUREMENTS.FIELD_Y_METERS / 2.0) {
                targetPose = SCORING.RED_PASSING_LOW_POSE;
                targetIsHub = false;
            } else {
                targetPose = SCORING.RED_PASSING_HIGH_POSE;
                targetIsHub = false;
            }
        }
        return targetPose;
    }

    private void toggleTracking() {
        trackingTarget = !trackingTarget;
        overrideTracking = false;
    }

    public void overrideTracking() {
        trackingTarget = false;
        overrideTracking = true;
        turret.holdPosition();

        if (distance <= 2.0) {
            shooter.runAtSpeed(1500, 0);
        } else if (2.0 < distance && distance <= 4.0) {
            shooter.runAtSpeed(1500, 1);
        } else {
            shooter.runAtSpeed(1500, 2);
        }
    }

    public Command overrideTrackingCommand() {
        return this.runOnce(() -> overrideTracking());
    }

    public void disableTracking() {
        trackingTarget = false;
        overrideTracking = false;
        turret.stop();
        shooter.stop();
    }

    public Command toggleTrackingCommand() {
        return this.runOnce(() -> toggleTracking());
    }

    public Command disableTrackingCommand() {
        return this.runOnce(() -> disableTracking());
    }

    public boolean IndexerJamming() {
        if (indexer.getIndexerCurrent() > 50) {
            return true;
        } else {
            return false;
        }
    }

    /**
     * @return Command to increase RPM offset by 50
     */
    public Command increaseRPMCommand() {
        return shooter.increaseRPMCommand();
    }

    public Command decreaseRPMCommand() {
        return shooter.decreaseRPMCommand();
    }

    public Command turretRightCommand() {
        return turret.turretRightCommand();
    }

    public Command turretLeftCommand() {
        return turret.turretLeftCommand();
    }

    public static double solveV0y(
            double thetaRad,
            double x, // radial distance to target
            double vRx, // robot tangential velocity
            double vRy, // robot radial velocity toward target
            double hI, // initial ball height
            double hF, // hub height
            double g // gravity
            ) {
        double dh = hF - hI;
        double tanTheta = Math.tan(thetaRad);

        DoubleUnaryOperator f =
                (v0y) -> {
                    double denom = v0y + vRy;
                    if (denom <= 0.0) {
                        return Double.NaN; // invalid physically
                    }

                    double horizSpeedRelativeRobot = Math.sqrt(v0y * v0y + vRx * vRx);

                    return tanTheta * horizSpeedRelativeRobot * x / denom
                            - 0.5 * g * x * x / (denom * denom)
                            - dh;
                };

        // Start just above the singularity v0y = -vRy
        double lower = -vRy + 1e-9;
        if (lower <= 0.0) {
            lower = 1e-9;
        }

        // Search for a sign change by scanning upward.
        double upper = lower + Math.max(10.0, Math.abs(x) * 10.0 + 10.0);
        double left = lower;
        double fLeft = f.applyAsDouble(left);

        for (int expand = 0; expand < 20; expand++) {
            double prevU = left;
            double prevF = fLeft;

            int samples = 2000;
            for (int i = 1; i <= samples; i++) {
                double u = lower + (upper - lower) * i / samples;
                double fu = f.applyAsDouble(u);

                if (Double.isFinite(prevF) && Double.isFinite(fu)) {
                    if (prevF == 0.0) {
                        return prevU;
                    }
                    if (prevF * fu <= 0.0) {
                        return bisect(f, prevU, u, 1e-5, 100);
                    }
                }

                prevU = u;
                prevF = fu;
            }

            // No root in this interval; expand and try again.
            upper *= 2.0;
        }

        throw new IllegalArgumentException("No physical root found for v0y.");
    }

    private static double bisect(
            DoubleUnaryOperator f, double a, double b, double tol, int maxIter) {
        double fa = f.applyAsDouble(a);
        double fb = f.applyAsDouble(b);

        if (!Double.isFinite(fa) || !Double.isFinite(fb)) {
            throw new IllegalArgumentException("Invalid bracket endpoints.");
        }
        if (fa * fb > 0.0) {
            throw new IllegalArgumentException("Bisection requires a sign change.");
        }

        for (int i = 0; i < maxIter; i++) {
            double m = 0.5 * (a + b);
            double fm = f.applyAsDouble(m);

            if (!Double.isFinite(fm)) {
                // Nudge away from singularities if needed.
                m = Math.nextUp(m);
                fm = f.applyAsDouble(m);
            }

            if (Math.abs(fm) < tol || 0.5 * (b - a) < tol) {
                return m;
            }

            if (fa * fm <= 0.0) {
                b = m;
                fb = fm;
            } else {
                a = m;
                fa = fm;
            }
        }

        return 0.5 * (a + b);
    }

    /**
     * Shoot on the Move
     * @param targetX x distance from target
     * @param targetY y distance from target
     * @param robotVelX x robot velocity
     * @param robotVelY y robot velocity
     * @return a pair of flywheel motor RPM and turret angle
     * Turret angle (degrees) is relative to the field, counterclockwise from x-axis
     * If no solutions exist, outputs (0, 0)
     */
    public Pair<Double, Double> SOTM(
            double targetX, double targetY, double robotVelX, double robotVelY, double robotOmega) {
        double dt = SmartDashboard.getNumber("SOTMdt", 2.0);
        double thetaRad = Math.toRadians(SCORING.TURRET_ANGLE);
        double robotVelXFeet = robotVelX * CONVERSIONS.METERS_TO_FEET;
        double robotVelYFeet = robotVelY * CONVERSIONS.METERS_TO_FEET;
        double targetXFeet = targetX * CONVERSIONS.METERS_TO_FEET - robotVelXFeet * dt;
        double targetYFeet = targetY * CONVERSIONS.METERS_TO_FEET - robotVelYFeet * dt;

        double x = Math.sqrt(targetXFeet * targetXFeet + targetYFeet * targetYFeet);

        double angleToHub = Math.atan2(targetYFeet, targetXFeet);
        double vRx = robotVelXFeet * Math.sin(angleToHub) - robotVelYFeet * Math.cos(angleToHub);
        double vRy = robotVelXFeet * Math.cos(angleToHub) + robotVelYFeet * Math.sin(angleToHub);
        try {
            double v0y =
                    solveV0y(
                            thetaRad,
                            x,
                            vRx,
                            vRy,
                            SCORING.INITIAL_BALL_HEIGHT,
                            SCORING.HUB_HEIGHT,
                            SCORING.GRAVITY);
            double v0x = -vRx; // if tangential motion is being canceled
            double totalSpeedRelativeRobot =
                    Math.sqrt(v0x * v0x + v0y * v0y)
                            * Math.sqrt(1 + Math.tan(thetaRad) * Math.tan(thetaRad));
            double flyRadiusFeet = SCORING.FLYWHEEL_RADIUS / 12.0;
            double adjustedK = kFactor + kAdjustment * x / CONVERSIONS.METERS_TO_FEET;
            if (x / CONVERSIONS.METERS_TO_FEET < 2) {
                adjustedK = 2.3;
            }
            double outputRPM =
                    adjustedK * (totalSpeedRelativeRobot / flyRadiusFeet) * (60.0 / (2 * Math.PI));

            double turretAngleToHub = Math.atan2(v0y, v0x);
            Logger.recordOutput(
                    SCORING.LOG_PATH + "Turret Angle To Hub Based on Hub Coordinate Systems",
                    turretAngleToHub);

            double turretFieldAngle =
                    (((Math.toDegrees(turretAngleToHub)
                                                    - (90.0 - Math.toDegrees(angleToHub))
                                                    - Math.toDegrees(robotOmega * dt)))
                                            % 360
                                    + 360)
                            % 360;
            Logger.recordOutput(
                    SCORING.LOG_PATH + "Field Angle Offset for Turret",
                    90 - Math.toDegrees(angleToHub));

            return new Pair<>(outputRPM * SCORING.FLYWHEEL_GEARING, turretFieldAngle);
        } catch (IllegalArgumentException e) {
            return new Pair<>(0.0, 0.0);
        }
    }

    public void updateDistance(double targetX, double targetY) {
        distance = Math.sqrt(Math.pow(targetX, 2) + Math.pow(targetY, 2));
    }

    /**
     * If the tracking system is toggled on, update the required turret angle and shooter speed
     * Includes Shoot On The Move
     **/
    @Override
    public void periodic() {
        double targetDistance;
        double shooterSpeed;
        double targetX;
        double targetY;
        double turretAngle;
        double rawVelX;
        double rawVelY;
        double omega;

        // Current robot pose and target pose
        Pose2d currentRobotPose = new Pose2d(0, 0, new Rotation2d(0));
        Pose2d currentTargetPose = SCORING.BLUE_HUB_POSE;

        Logger.recordOutput(SCORING.LOG_PATH + "Tracking", trackingTarget);

        // get the current robot position and select the target
        currentRobotPose = swerve.getCurrentOdometryPosition();
        currentTargetPose = getTarget(currentRobotPose);

        Logger.recordOutput(SCORING.LOG_PATH + "target", currentTargetPose);
        targetDistance =
                currentRobotPose.getTranslation().getDistance(currentTargetPose.getTranslation());
        Logger.recordOutput(SCORING.LOG_PATH + "Target Distance", targetDistance);

        if (indexer.indexerRunning) {
            leds.displayindexerRunningForward();
        }

        if (indexer.reverseIndexerRunning) {
            leds.displayindexerRunningReverse();
        }

        if (indexer.indexerJamming) {
            SmartDashboard.putBoolean("Indexer Jamming", true);
        }

        if (trackingTarget) {
            if (indexer.indexerRunning) {
                leds.displayindexerRunningForward();
            } else if (turret.canShoot()) {
                leds.setCanShoot();
                SmartDashboard.putBoolean("Can shoot", true);
            } else {
                leds.setCannotShoot();
            }

            // calculate the distance to the target position
            targetDistance =
                    currentRobotPose
                            .getTranslation()
                            .getDistance(currentTargetPose.getTranslation());
            targetX = currentTargetPose.getX() - currentRobotPose.getX();
            targetY = currentTargetPose.getY() - currentRobotPose.getY();

            ChassisVelocities velocityVector = swerve.getRobotRelativeSpeeds();
            ChassisVelocities fieldRelative =
                    ChassisVelocities.fromRobotRelativeSpeeds(velocityVector, swerve.getYaw());

            rawVelX = fieldRelative.vx;
            rawVelY = fieldRelative.vy;
            omega = fieldRelative.omega;

            filterVelX = filterVelX * velocityFilter + rawVelX * (1 - velocityFilter);
            filterVelY = filterVelY * velocityFilter + rawVelY * (1 - velocityFilter);

            Pair<Double, Double> SOTMResults =
                    SOTM(targetX, targetY, filterVelX, filterVelY, omega);
            turretAngle = SOTMResults.getSecond() + turret.getTurretAngleOffset();
            // Update distance to target and set shooter speed
            updateDistance(targetX, targetY);
            shooterSpeed = shooter.shootSpeed(distance) + shooter.getShooterSpeedOffset();

            // Log the current distance-to-target and shooter speed for debugging
            Logger.recordOutput(
                    SCORING.LOG_PATH + "Shooter Speed", shooterSpeed); // rotations per second
            Logger.recordOutput(SCORING.LOG_PATH + "Turret Field-relative Angle", turretAngle);

            // Update turret angle and shooter speed
            turret.TurrettoAngle(currentRobotPose, turretAngle);

            if (distance <= 2.0) {
                shooter.runAtSpeed(shooterSpeed, 0);
            } else if (2.0 < distance && distance <= 4.0) {
                shooter.runAtSpeed(shooterSpeed, 1);
            } else {
                shooter.runAtSpeed(shooterSpeed, 2);
            }

        } else {
            // Shut down the shooter motors. The turret will hold the last position, so we don't
            // need to send any command to it.
            if (!overrideTracking && !RobotState.isDisabled() && !indexer.indexerRunning) {
                leds.setOff();
                shooter.stop();
            }
        }
    }
}

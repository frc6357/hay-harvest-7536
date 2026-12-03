package frc.robot;

import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Seconds;

import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.path.PathConstraints;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.units.measure.AngularAcceleration;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import frc.robot.subsystems.drive.GeneratedConstants;
import frc.robot.subsystems.drive.SKTargetPoint;

public final class Konstants
{
    public static final class DriveConstants {
        
        public static final LinearVelocity kMaxSpeed = GeneratedConstants.kSpeedAt12Volts; // kSpeedAt12Volts desired top speed
        public static final LinearVelocity kMaxSpeedFAST = kMaxSpeed.times(1.75);
        public static final LinearVelocity kMaxSpeedSLOW = kMaxSpeed.times(0.35);
        
        public static final AngularVelocity kMaxAngularRate = RotationsPerSecond.of(1.25); // 3/4 of a rotation per second max angular velocity
        public static final AngularVelocity kMaxAngularRateFAST = kMaxAngularRate.times(2); // 1.5 rotations per second max angular velocity
        public static final AngularVelocity kMaxAngularRateSLOW = kMaxAngularRate.times(0.333); // 1/4 of a rotation per second max angular velocity
        
        public static final LinearAcceleration kMaxTeleopLinAcceleration = kMaxSpeed.div(Seconds.of(0.33));
        public static final AngularAcceleration kMaxTeleopRotAcceleration = kMaxAngularRate.div(Seconds.of(0.33));

        public static final class RotationAligningConstants {
            public static final double kP = 0.85;
            public static final double kI = 0.1;
            public static final double kD = 0.03;

            public static final Rotation2d[] kBumpJumpAngles = new Rotation2d[] {
                Rotation2d.fromDegrees(45),
                Rotation2d.fromDegrees(135),
                Rotation2d.fromDegrees(-45),
                Rotation2d.fromDegrees(-135)
            };
        }
    }

    // Can be used to make more target points- one dynamic one is all you really need
    public static final class TargetPointConstants {
        public enum TargetPoint {
            kOperatorControlled(
                new SKTargetPoint(new Translation2d(0, 0), "Operator")
            );

            public SKTargetPoint point;

            private TargetPoint(SKTargetPoint point) {
                this.point = point;
            }
        }
    }

    public static final class SwerveConstants
    {
        // swerve chassis width and length in inches 
        public static final double kChassisLength = 27.5;
        public static final double kChassisWidth = 27.5; 
    }

    public static final class AutoConstants
    {
        // PID Constants
        public static final PIDConstants kTranslationPIDConstants = new PIDConstants(6.4, 0.05, 0);
        public static final PIDConstants kRotationPIDConstants    = new PIDConstants(6, 0.4, 0.0);

        public static final PPHolonomicDriveController pathConfig = new PPHolonomicDriveController(kTranslationPIDConstants, kRotationPIDConstants);

        // Tweak if needed- or make a new set of constraints for your specific scenario
        public static final PathConstraints kDefaultPathfindingConstraints = new PathConstraints(
            4.0, 3.65, 
            540, 720, 
            12, false);
    }

    public static final class VisionConstants { // Each limelight has a greek letter name and an individual class for their own set of constants
        public static final AprilTagFieldLayout kAprilTagFieldLayout = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltAndymark);

        public static final int kAprilTagPipeline = 0; // Default Apriltag pipeline value for all Limelights

        /* Example:
        public static final class RightLimelight {
            // Network/pipeline values
            public static final String kName = "right-limelight"; // NetworkTable name and hostname

            // Translation (in meters) from center of robot
            public static final double kForward = 0.17145; // (z) meters forward of center; negative is backwards
            public static final double kRight = 0.27305; // (x) meters right of center; negative is left
            public static final double kUp = 0.28575; // (y) meters up of center; negative is down (how did you get a limelight down there???)

            // Rotation of limelight (in degrees and yaw)
            public static final double kRoll = 0; // (roll) degrees tilted clockwise/ccw from 0° level [think plane wings tilting cw/ccw]
            public static final double kPitch = 0; // (pitch) degrees tilted up/down from 0° level [think plane nose tilting up/down]
            public static final double kYaw = 5; // (yaw) yaw rotated clockwise/ccw from 0° North [think of a compass facing cw/ccw]

            public static final boolean kAttached = true;
        }
        */
    }

    /** Constants that are used when defining filters for controllers */
    public static final class OIConstants
    {
        // Controller constraints
        public static final double kJoystickDeadband = 0.15;
    }

    public static final class ExampleConstants
    {
        public static final double kExampleSpeed = 0.5;  //percentage based where 1.0 is max power and 0.0 is minimum
    }

    public static final class LauncherConstants {

        //initialize PID values
        public static final double kLauncherA = 0.0;
        public static final double kLauncherV = 0.093;
        public static final double kLauncherS = 0.25;

        public static final double kWheelRadius = .0381; // meters (1.5 inch radius)
        public static final double kSlipRatio = 0.85; // Ball velocity / wheel velocity (1.0 = no slip, < 1.0 = ball slower)
        public static final double kShooterTolerance = 0.5; // +/- rps
        public static final double kTargetlaunchVelocity = 5; //meters per second
        public static final double kTargetMotorRPS = 15.665; //matches with kTargetLaunchVelocity
        public static final double kCoastLauncherRPS = 0.25; //RPS of launcher when waiting to shoots
        public static final double kStopLauncher = 0; // velocity/motorRPS of stopped motor

        public static final class Slot0 {
            public static final double kP = 1.8;
            public static final double kI = 0;
            public static final double kD = 0;
        }
        public static final class Slot1 {
            public static final double kP = 0.5;
            public static final double kI = 0;
            public static final double kD = 0;
        }
    }

    public static final class IntakeConstants
    {
        // Roller runs open loop on voltage so speed doesn't drop as the battery sags
        public static final double kIntakeRollerIntakeVolts = 8.0;
        public static final double kIntakeRollerEjectVolts = -6.0;
        public static final double kIntakeRollerFeedVolts = 4.0; // pushes the held ball up into the launcher
        public static final int kIntakeRollerCurrentLimit = 40; // amps
        // When the sensor first sees a ball, briefly run the roller backward to kill its momentum, then stop.
        // Raise the volts or time if the ball still carries into the launcher, lower them if it gets pushed back out
        public static final double kIntakeRollerBrakeVolts = -4.0;
        public static final double kIntakeRollerBrakeTime = 0.1; // seconds

        public static final double kIntakePivotMotorP = 0.3; // starting estimate - tune after gravity volts
        public static final double kIntakePivotMotorI = 0.0;
        public static final double kIntakePivotMotorD = 0.0;

        // Pivot positions are in motor rotations (no conversion factor set) - measure these on the robot
        public static final double kIntakePivotStowed = 0.0;
        public static final double kIntakePivotDeployed = 1.5; // 54 deg of arm travel at 10:1 (54 / 360 * 10)
        public static final double kIntakePivotTolerance = 0.05; // rotations from target that counts as "at target" (~2 deg of arm)
        public static final double kIntakeRollerStartTolerance = 0.25; // how close to deployed before the rollers start (~9 deg of arm)

        public static final int kIntakePivotCurrentLimit = 60; // amps, applied to both pivot motors
        public static final double kIntakePivotMaxOutput = 0.25; // speed cap for the pivot PID, 0 to 1
        public static final double kIntakePivotSoftLimitMargin = 0.15; // rotations the pivot may go past stowed/deployed (~5 deg of arm)

        // Gravity feedforward - volts needed to hold the arm still when it's level
        public static final double kIntakePivotGravityVolts = 2.0; // starting estimate, expect ~2.5-3 for 15 lb at 10:1
        public static final double kIntakePivotGearRatio = 10.0; // motor rotations per one full rotation of the arm
        public static final double kIntakePivotStowedAngle = 84.0; // degrees above level when stowed (deployed is 30 above level + 54 of travel)

        // CANrange ball sensor - measured 0.80 m with a ball (empty reading not measured yet - must be above 0.87).
        // Detects below threshold - hysteresis (0.83), clears above threshold + hysteresis (0.87)
        public static final double kIntakeBallDetectDistance = 0.25; // meters
        public static final double kIntakeBallDetectHysteresis = 0.02; // meters, stops the detection flickering at the edge
    }

    public static final String kCANivoreName = "SwerveCANivore";

    /** The file that is used for system instantiation at runtime */
    public static final String SUBSYSTEMFILE = "Subsystems.json";
}


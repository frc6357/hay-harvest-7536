package frc.robot.subsystems.Intake;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.hardware.CANrange;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import static frc.robot.Ports.IntakePorts.kIntakeCANrange;
import static frc.robot.Ports.IntakePorts.kIntakePivotFollower;
import static frc.robot.Ports.IntakePorts.kIntakePivotMotor;
import static frc.robot.Ports.IntakePorts.kIntakeRollerMotor;

import org.littletonrobotics.junction.Logger;

import static frc.robot.Konstants.IntakeConstants.kIntakeBallDetectDistance;
import static frc.robot.Konstants.IntakeConstants.kIntakeBallDetectHysteresis;
import static frc.robot.Konstants.IntakeConstants.kIntakePivotCurrentLimit;
import static frc.robot.Konstants.IntakeConstants.kIntakePivotDeployed;
import static frc.robot.Konstants.IntakeConstants.kIntakePivotGearRatio;
import static frc.robot.Konstants.IntakeConstants.kIntakePivotGravityVolts;
import static frc.robot.Konstants.IntakeConstants.kIntakePivotMaxOutput;
import static frc.robot.Konstants.IntakeConstants.kIntakePivotMotorD;
import static frc.robot.Konstants.IntakeConstants.kIntakePivotMotorI;
import static frc.robot.Konstants.IntakeConstants.kIntakePivotMotorP;
import static frc.robot.Konstants.IntakeConstants.kIntakePivotSoftLimitMargin;
import static frc.robot.Konstants.IntakeConstants.kIntakePivotStowed;
import static frc.robot.Konstants.IntakeConstants.kIntakePivotStowedAngle;
import static frc.robot.Konstants.IntakeConstants.kIntakePivotTolerance;
import static frc.robot.Konstants.IntakeConstants.kIntakeRollerBrakeTime;
import static frc.robot.Konstants.IntakeConstants.kIntakeRollerBrakeVolts;
import static frc.robot.Konstants.IntakeConstants.kIntakeRollerCurrentLimit;
import static frc.robot.Konstants.IntakeConstants.kIntakeRollerEjectVolts;
import static frc.robot.Konstants.IntakeConstants.kIntakeRollerFeedVolts;
import static frc.robot.Konstants.IntakeConstants.kIntakeRollerIntakeVolts;

import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import lombok.Getter;
import lombok.Setter;

public class SKIntake extends SubsystemBase {

    SparkFlex intakeRollerMotor = new SparkFlex(kIntakeRollerMotor.ID, MotorType.kBrushless);
    SparkFlex intakePivotMotor = new SparkFlex(kIntakePivotMotor.ID, MotorType.kBrushless);
    SparkFlex intakePivotFollower = new SparkFlex(kIntakePivotFollower.ID, MotorType.kBrushless);

    // Distance sensor that sees the ball once it's pulled into the intake
    CANrange ballSensor = new CANrange(kIntakeCANrange.ID, new CANBus(kIntakeCANrange.bus));
    StatusSignal<Boolean> ballDetectedSignal = ballSensor.getIsDetected();
    StatusSignal<Distance> ballDistanceSignal = ballSensor.getDistance();

    SparkFlexConfig rollerConfig = new SparkFlexConfig();
    SparkFlexConfig pivotConfig = new SparkFlexConfig();
    SparkFlexConfig pivotFollowerConfig = new SparkFlexConfig();

    @Getter
    @Setter
    public boolean isIntakeDeployed = false;

    public boolean isIntakeAtTarget = false;

    // Updated every loop in periodic, so commands always see this loop's reading
    @Getter
    private boolean hasBall = false;

    // When hasBall last went from false to true, so the roller knows how long to brake for
    private double ballSeenTime = 0.0;

    // Last position the pivot was told to go to (or was left at by manual control) - the hold command keeps it here
    @Getter
    private double pivotTargetPosition = kIntakePivotStowed;

    public SKIntake() {

        rollerConfig.inverted(true);
        rollerConfig.idleMode(IdleMode.kBrake); // stop the roller quickly once a ball is seen, so it doesn't carry into the launcher
        rollerConfig.smartCurrentLimit(kIntakeRollerCurrentLimit);

        pivotConfig.inverted(false);
        pivotConfig.idleMode(IdleMode.kBrake); // keeps the intake from dropping when disabled
        pivotConfig.smartCurrentLimit(kIntakePivotCurrentLimit);
        pivotConfig.closedLoop
            .p(kIntakePivotMotorP)
            .i(kIntakePivotMotorI)
            .d(kIntakePivotMotorD)
            .outputRange(-kIntakePivotMaxOutput, kIntakePivotMaxOutput) // speed cap so the pivot doesn't slam
            .allowedClosedLoopError(kIntakePivotTolerance, ClosedLoopSlot.kSlot0);

        // Soft limits a little past stowed/deployed so a bad setpoint or manual control can't drive into the frame.
        // min/max so this works no matter which direction deployed is
        pivotConfig.softLimit
            .forwardSoftLimit(Math.max(kIntakePivotStowed, kIntakePivotDeployed) + kIntakePivotSoftLimitMargin)
            .forwardSoftLimitEnabled(true)
            .reverseSoftLimit(Math.min(kIntakePivotStowed, kIntakePivotDeployed) - kIntakePivotSoftLimitMargin)
            .reverseSoftLimitEnabled(true);

        // Follow mode only copies the output, so the follower needs its own brake mode and current limit
        pivotFollowerConfig.follow(intakePivotMotor, true);
        pivotFollowerConfig.idleMode(IdleMode.kBrake);
        pivotFollowerConfig.smartCurrentLimit(kIntakePivotCurrentLimit);

        intakeRollerMotor.configure(rollerConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
        intakePivotMotor.configure(pivotConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);
        intakePivotFollower.configure(pivotFollowerConfig, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters);

        CANrangeConfiguration ballSensorConfig = new CANrangeConfiguration();
        ballSensorConfig.ProximityParams
            .withProximityThreshold(kIntakeBallDetectDistance)
            .withProximityHysteresis(kIntakeBallDetectHysteresis);
        ballSensor.getConfigurator().apply(ballSensorConfig);

        // Robot must be powered on with the intake stowed, so that's where the encoder starts
        intakePivotMotor.getEncoder().setPosition(kIntakePivotStowed);

        // Whenever no other command is using the intake, hold the pivot at its last target
        setDefaultCommand(holdPivotCommand());
    }

    /** Runs the roller at a voltage - positive pulls game pieces in, negative spits them out */
    public void runIntakeRollers(double volts) {
        intakeRollerMotor.setVoltage(volts);
    }

    public void stopIntakeRollers() {
        intakeRollerMotor.stopMotor();
    }

    /**
     * Call every loop while holding a ball: runs the roller backward for a moment right after the ball is
     * seen to stop it carrying into the launcher, then stops the roller
     */
    public void stopRollersForBall() {
        if (isBallBraking()) {
            runIntakeRollers(kIntakeRollerBrakeVolts);
        } else {
            stopIntakeRollers();
        }
    }

    /** True while the roller is still doing its reverse kick after a ball was seen */
    public boolean isBallBraking() {
        return hasBall && Timer.getFPGATimestamp() - ballSeenTime < kIntakeRollerBrakeTime;
    }

    /**
     * Runs the roller inward while scheduled, but stops it once the sensor sees a ball so the ball is held
     * in the intake. Stops when ended. Keeps holding the pivot meanwhile
     */
    public Command runRollersIntakeCommand() {
        return runEnd(
            () -> {
                if (hasBall) {
                    stopRollersForBall();
                } else {
                    runIntakeRollers(kIntakeRollerIntakeVolts);
                }
                setPivotPosition(pivotTargetPosition);
            },
            this::stopIntakeRollers).withName("Intake Rollers In");
    }

    /** Runs the roller inward to push the held ball into the launcher, ignoring the ball sensor */
    public Command feedLauncherCommand() {
        return rollerCommand(kIntakeRollerFeedVolts).withName("Intake Feed Launcher");
    }

    /** Runs the roller outward while scheduled, stops it when ended. Keeps holding the pivot meanwhile */
    public Command runRollersEjectCommand() {
        return rollerCommand(kIntakeRollerEjectVolts).withName("Intake Rollers Eject");
    }

    // Roller commands require this subsystem, which interrupts the hold command, so they keep the pivot held themselves
    private Command rollerCommand(double volts) {
        return runEnd(
            () -> {
                runIntakeRollers(volts);
                setPivotPosition(pivotTargetPosition);
            },
            this::stopIntakeRollers);
    }

    /**
     * Moves the pivot to a position (motor rotations) using the Spark's onboard PID, plus a gravity feedforward.
     * The feedforward depends on the arm's angle, so this needs to be called every loop (the hold command does this)
     */
    public void setPivotPosition(double position) {
        pivotTargetPosition = position;
        intakePivotMotor.getClosedLoopController().setSetpoint(
            position, ControlType.kPosition, ClosedLoopSlot.kSlot0, getGravityFeedforward());
    }

    /** Angle of the arm in degrees above level, worked out from the encoder (which reads 0 at stowed) */
    public double getPivotAngleDegrees() {
        double towardDeployed = Math.signum(kIntakePivotDeployed - kIntakePivotStowed);
        double degreesMovedTowardDeployed =
            towardDeployed * (getPivotPosition() - kIntakePivotStowed) / kIntakePivotGearRatio * 360.0;
        return kIntakePivotStowedAngle - degreesMovedTowardDeployed;
    }

    /** Volts that cancel gravity - strongest when the arm is level, zero when straight up, always pushes the arm up */
    private double getGravityFeedforward() {
        double towardDeployed = Math.signum(kIntakePivotDeployed - kIntakePivotStowed);
        return -towardDeployed * kIntakePivotGravityVolts * Math.cos(Math.toRadians(getPivotAngleDegrees()));
    }

    /**
     * Drives the pivot open loop (for manual control). The current position becomes the hold target,
     * so the pivot stays wherever it was left. A manual command using this must require this subsystem
     * so it interrupts the hold command instead of fighting it.
     */
    public void runPivotManual(double speed) {
        intakePivotMotor.set(speed);
        pivotTargetPosition = intakePivotMotor.getEncoder().getPosition();
    }

    public double getPivotPosition() {
        return intakePivotMotor.getEncoder().getPosition();
    }

    /** True if the pivot's actual position is within tolerance of the given position */
    public boolean isPivotNear(double position) {
        return Math.abs(getPivotPosition() - position) <= kIntakePivotTolerance;
    }

    /** Keeps refreshing the closed loop to the last target position */
    public Command holdPivotCommand() {
        return run(() -> setPivotPosition(pivotTargetPosition)).withName("Hold Intake Pivot");
    }

    public void deployIntake() {
        setPivotPosition(kIntakePivotDeployed);
        isIntakeDeployed = true;
    }

    public void stowIntake() {
        setPivotPosition(kIntakePivotStowed);
        isIntakeDeployed = false;
    }

    /** Stops the pivot where it is and holds it there */
    public void stopIntakePivot() {
        setPivotPosition(intakePivotMotor.getEncoder().getPosition());
    }

    @Override
    public void periodic() {
        isIntakeAtTarget = intakePivotMotor.getClosedLoopController().isAtSetpoint();
        updateHasBall();
        logOutputs();
    }

    /**
     * Works out hasBall from the distance reading here instead of trusting the CANrange's own IsDetected,
     * so it still works if the proximity config didn't get applied at boot. Same threshold and hysteresis:
     * detects below threshold - hysteresis, clears above threshold + hysteresis
     */
    private void updateHasBall() {
        ballDistanceSignal.refresh();
        if (!ballDistanceSignal.getStatus().isOK()) {
            return; // bad/missing reading - keep the last value instead of flickering
        }
        double distance = ballDistanceSignal.getValueAsDouble();
        if (distance < kIntakeBallDetectDistance - kIntakeBallDetectHysteresis) {
            if (!hasBall) {
                ballSeenTime = Timer.getFPGATimestamp();
            }
            hasBall = true;
        } else if (distance > kIntakeBallDetectDistance + kIntakeBallDetectHysteresis) {
            hasBall = false;
        }
    }

    public void logOutputs() {
        Logger.recordOutput("Intake Roller Motor Speed", intakeRollerMotor.getEncoder().getVelocity());
        Logger.recordOutput("Intake Roller Current", intakeRollerMotor.getOutputCurrent());
        // What the Spark is actually outputting (-1 to 1) - should drop to 0 once Intake Has Ball goes true
        Logger.recordOutput("Intake Roller Applied Output", intakeRollerMotor.getAppliedOutput());
        // Which command is using the intake right now, to check the right one is running
        Logger.recordOutput("Intake Current Command", getCurrentCommand() == null ? "none" : getCurrentCommand().getName());
        Logger.recordOutput("Intake Pivot Position", intakePivotMotor.getEncoder().getPosition());
        Logger.recordOutput("Intake Pivot Target Position", pivotTargetPosition);
        Logger.recordOutput("Intake Pivot Angle", getPivotAngleDegrees());
        Logger.recordOutput("Intake Pivot Gravity FF Volts", getGravityFeedforward());
        Logger.recordOutput("Is Intake Pivot At Target Position", isIntakeAtTarget);
        // Follower position should move the opposite way to the leader's when the arm moves (since it's inverted)
        Logger.recordOutput("Intake Pivot Follower Position", intakePivotFollower.getEncoder().getPosition());
        Logger.recordOutput("Intake Pivot Current", intakePivotMotor.getOutputCurrent());
        Logger.recordOutput("Intake Pivot Follower Current", intakePivotFollower.getOutputCurrent());
        Logger.recordOutput("Intake Has Ball", hasBall);
        // Use this to pick kIntakeBallDetectDistance - note the reading with and without a ball in the intake
        Logger.recordOutput("Intake Ball Sensor Distance", ballDistanceSignal.getValueAsDouble());
        // Should say OK - anything else (e.g. RxTimeout) means the code can't reach the CANrange, so check its ID/bus
        Logger.recordOutput("Intake Ball Sensor Status", ballDistanceSignal.getStatus().toString());
        // The CANrange's own detection, to compare against Intake Has Ball
        Logger.recordOutput("Intake Ball Sensor IsDetected", ballDetectedSignal.refresh().getValue());
    }
    
}

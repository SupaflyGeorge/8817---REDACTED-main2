package frc.robot.subsystems.drivetrain;

import static edu.wpi.first.units.Units.*;

import java.util.Optional;
import java.util.function.Supplier;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ApplyRobotSpeeds;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.commands.PathPlannerAuto;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.RobotController;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;

import frc.robot.generated.TunerConstants.TunerSwerveDrivetrain;

/**
 * CTRE Tuner X generated drivetrain + Command-based wrapper
 * with hardened PathPlanner configuration.
 */
public class CommandSwerveDrivetrain extends TunerSwerveDrivetrain implements Subsystem {
  private static final double kSimLoopPeriod = 0.004; // 4 ms
  private Notifier m_simNotifier = null;
  private double m_lastSimTime;

  /* Blue alliance sees forward as 0 degrees (toward red alliance wall) */
  private static final Rotation2d kBlueAlliancePerspectiveRotation = Rotation2d.kZero;
  /* Red alliance sees forward as 180 degrees (toward blue alliance wall) */
  private static final Rotation2d kRedAlliancePerspectiveRotation = Rotation2d.k180deg;
  /* Keep track if we've ever applied the operator perspective before or not */
  private boolean m_hasAppliedOperatorPerspective = false;

  // PathPlanner drive request (robot-relative chassis speeds)
  private final ApplyRobotSpeeds m_ppRobotSpeedsRequest = new SwerveRequest.ApplyRobotSpeeds();

  private boolean m_pathPlannerConfigured = false;
  private boolean m_attemptedPathPlannerConfig = false; // so we can warn once

  /* Swerve requests to apply during SysId characterization */
  private final SwerveRequest.SysIdSwerveTranslation m_translationCharacterization =
      new SwerveRequest.SysIdSwerveTranslation();
  private final SwerveRequest.SysIdSwerveSteerGains m_steerCharacterization =
      new SwerveRequest.SysIdSwerveSteerGains();
  private final SwerveRequest.SysIdSwerveRotation m_rotationCharacterization =
      new SwerveRequest.SysIdSwerveRotation();

  /* SysId routine for characterizing translation. */
  private final SysIdRoutine m_sysIdRoutineTranslation =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              null, // default ramp rate
              Volts.of(4), // step voltage
              null,
              state -> SignalLogger.writeString("SysIdTranslation_State", state.toString())),
          new SysIdRoutine.Mechanism(
              output -> setControl(m_translationCharacterization.withVolts(output)),
              null,
              this));

  /* SysId routine for characterizing steer. */
  private final SysIdRoutine m_sysIdRoutineSteer =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              null,
              Volts.of(7),
              null,
              state -> SignalLogger.writeString("SysIdSteer_State", state.toString())),
          new SysIdRoutine.Mechanism(
              volts -> setControl(m_steerCharacterization.withVolts(volts)),
              null,
              this));

  /* SysId routine for characterizing rotation. */
  private final SysIdRoutine m_sysIdRoutineRotation =
      new SysIdRoutine(
          new SysIdRoutine.Config(
              Volts.of(Math.PI / 6).per(Second),
              Volts.of(Math.PI),
              null,
              state -> SignalLogger.writeString("SysIdRotation_State", state.toString())),
          new SysIdRoutine.Mechanism(
              output -> {
                setControl(m_rotationCharacterization.withRotationalRate(output.in(Volts)));
                SignalLogger.writeDouble("Rotational_Rate", output.in(Volts));
              },
              null,
              this));

  private SysIdRoutine m_sysIdRoutineToApply = m_sysIdRoutineTranslation;

  // -------------------------------
  // Constructors
  // -------------------------------
  public CommandSwerveDrivetrain(
      SwerveDrivetrainConstants drivetrainConstants,
      SwerveModuleConstants<?, ?, ?>... modules) {
    super(drivetrainConstants, modules);
    if (Utils.isSimulation()) startSimThread();
  }

  public CommandSwerveDrivetrain(
      SwerveDrivetrainConstants drivetrainConstants,
      double odometryUpdateFrequency,
      SwerveModuleConstants<?, ?, ?>... modules) {
    super(drivetrainConstants, odometryUpdateFrequency, modules);
    if (Utils.isSimulation()) startSimThread();
  }

  public CommandSwerveDrivetrain(
      SwerveDrivetrainConstants drivetrainConstants,
      double odometryUpdateFrequency,
      Matrix<N3, N1> odometryStandardDeviation,
      Matrix<N3, N1> visionStandardDeviation,
      SwerveModuleConstants<?, ?, ?>... modules) {
    super(drivetrainConstants, odometryUpdateFrequency, odometryStandardDeviation, visionStandardDeviation, modules);
    if (Utils.isSimulation()) startSimThread();
  }

  // -------------------------------
  // PathPlanner (hardened)
  // -------------------------------

  /** Call this once on boot (RobotContainer). Safe to call multiple times. */
  public void configurePathPlanner() {
    if (m_pathPlannerConfigured) return;

    // Only attempt once unless you reboot (so you don’t spam DS)
    if (m_attemptedPathPlannerConfig && !m_pathPlannerConfigured) return;
    m_attemptedPathPlannerConfig = true;

    try {
      // This requires that you exported PathPlanner GUI settings to deploy.
      // Usually: src/main/deploy/pathplanner/settings.json (and other files)
      final RobotConfig config = RobotConfig.fromGUISettings();

      AutoBuilder.configure(
          () -> this.getState().Pose, // Pose supplier
          this::resetPose,            // Reset pose
          () -> this.getState().Speeds, // Robot-relative chassis speeds (CTRE state)
          speeds -> this.setControl(m_ppRobotSpeedsRequest.withSpeeds(speeds)), // Apply robot-relative speeds
          new PPHolonomicDriveController(
              new PIDConstants(5.0, 0.0, 0.0), // Translation PID (tune later)
              new PIDConstants(5.0, 0.0, 0.0)  // Rotation PID (tune later)
          ),
          config,
          () -> DriverStation.getAlliance().orElse(Alliance.Blue) == Alliance.Red, // mirror on red
          this
      );

      m_pathPlannerConfigured = true;
      DriverStation.reportWarning("PathPlanner configured OK.", false);

    } catch (Exception e) {
      m_pathPlannerConfigured = false;
      DriverStation.reportError(
          "PathPlanner configure FAILED. Most common cause: GUI settings not exported to "
              + "src/main/deploy/pathplanner/. Open PathPlanner -> Robot Config -> Export/Save. "
              + "Error: " + e.getMessage(),
          e.getStackTrace());
    }
  }

  public boolean isPathPlannerConfigured() {
    return m_pathPlannerConfigured;
  }

  /**
   * Convenience helper: returns a safe auto command.
   * If PP isn't configured, it returns Commands.none() and reports an error.
   */
  public Command getAutoCommand(String autoName) {
    configurePathPlanner();

    if (!m_pathPlannerConfigured) {
      DriverStation.reportError("Auto '" + autoName + "' requested but PathPlanner is NOT configured.", false);
      return Commands.none();
    }

    try {
      return new PathPlannerAuto(autoName);
    } catch (Exception e) {
      DriverStation.reportError("Failed to create PathPlannerAuto '" + autoName + "': " + e.getMessage(), e.getStackTrace());
      return Commands.none();
    }
  }

  // -------------------------------
  // Commands helpers
  // -------------------------------
  public Command applyRequest(Supplier<SwerveRequest> request) {
    return run(() -> this.setControl(request.get()));
  }

  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return m_sysIdRoutineToApply.quasistatic(direction);
  }

  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return m_sysIdRoutineToApply.dynamic(direction);
  }

  // -------------------------------
  // Periodic
  // -------------------------------
  @Override
  public void periodic() {
    // Apply operator perspective automatically when disabled (and once on boot)
    if (!m_hasAppliedOperatorPerspective || DriverStation.isDisabled()) {
      DriverStation.getAlliance().ifPresent(allianceColor -> {
        setOperatorPerspectiveForward(
            allianceColor == Alliance.Red
                ? kRedAlliancePerspectiveRotation
                : kBlueAlliancePerspectiveRotation
        );
        m_hasAppliedOperatorPerspective = true;
      });
    }
  }

  // -------------------------------
  // Simulation
  // -------------------------------
  private void startSimThread() {
    m_lastSimTime = Utils.getCurrentTimeSeconds();

    m_simNotifier = new Notifier(() -> {
      final double currentTime = Utils.getCurrentTimeSeconds();
      final double deltaTime = currentTime - m_lastSimTime;
      m_lastSimTime = currentTime;
      updateSimState(deltaTime, RobotController.getBatteryVoltage());
    });

    m_simNotifier.startPeriodic(kSimLoopPeriod);
  }

  // -------------------------------
  // Vision timestamp compatibility wrappers
  // -------------------------------
  @Override
  public void addVisionMeasurement(Pose2d visionRobotPoseMeters, double timestampSeconds) {
    super.addVisionMeasurement(visionRobotPoseMeters, Utils.fpgaToCurrentTime(timestampSeconds));
  }

  @Override
  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
    super.addVisionMeasurement(
        visionRobotPoseMeters,
        Utils.fpgaToCurrentTime(timestampSeconds),
        visionMeasurementStdDevs
    );
  }

  @Override
  public Optional<Pose2d> samplePoseAt(double timestampSeconds) {
    return super.samplePoseAt(Utils.fpgaToCurrentTime(timestampSeconds));
  }
}
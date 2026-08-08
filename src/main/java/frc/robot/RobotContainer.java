// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

// NOTE: maple-sim is still used for the DRIVETRAIN simulation (SwerveDriveSimulation /
// ModuleIOTalonFXSim). Only its game-piece simulation was replaced by FuelSim.
import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.seasonspecific.evergreen.ArenaEvergreen;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;
import org.photonvision.PhotonCamera;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import java.util.ArrayList;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ParallelDeadlineGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.commands.DriveCommands;
import frc.robot.generated.TunerConstants;
import frc.robot.util.FuelSim;
import frc.robot.util.HubShotSolver;
import frc.robot.subsystems.Hood.Hood;
import frc.robot.subsystems.Intake.Intake;
// TODO(turret): Turret subsystem is unfinished and does not compile. Disabled so the
// project builds; source parked unchanged at subsystems/Turret.java.disabled.
// import frc.robot.subsystems.Turret.Turret;
import frc.robot.subsystems.Shooter.Shooter;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.GyroIOSim;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOTalonFXReal;
import frc.robot.subsystems.drive.ModuleIOTalonFXSim;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionIOPhotonVision;
import frc.robot.subsystems.vision.VisionIOPhotonVisionSim;
import frc.robot.util.HubShotSolver;
import frc.robot.util.TunableController;
import frc.robot.subsystems.vision.VisionIO;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;


public class RobotContainer {

  PhotonCamera leftCam = new PhotonCamera("LeftCam");
PhotonCamera rightCam = new PhotonCamera("RightCam");
    private SwerveDriveSimulation driveSimulation = null;
        private final Drive driveSub;
            private final Vision visionpose;

private final LoggedDashboardChooser<Command> autoChooser;




// robotToCam: translation (x forward, y left, z up) and rotation (roll, pitch, yaw)
Transform3d robotToLeftCam  = new Transform3d(
    new Translation3d(Units.inchesToMeters(2), Units.inchesToMeters(0.003), Units.inchesToMeters(17)),
    new Rotation3d(0.0, Math.toRadians(-15), Math.toRadians(180))
);

Transform3d robotToRightCam = new Transform3d(
    new Translation3d(0.25, -0.18, 0.45),
    new Rotation3d(0.0, Math.toRadians(-15), Math.toRadians(-10))
);



    private final Shooter shooter = new Shooter();
    private final Hood hood = new Hood();
    private final Intake intake = new Intake();
    // TODO(turret): re-enable once Turret compiles
    // private final Turret turret;

    /** Fuel physics simulation. Sim-only; see configureFuelSim(). */
    public final FuelSim fuelSim = new FuelSim();

    // Bumper-to-bumper dimensions used for fuel/robot collision. The modules sit at +/-11 in,
    // giving a 22 in wheelbase; 32 in is a typical frame + bumpers around that. Confirm against
    // the real robot.
    private static final Distance ROBOT_WIDTH = Inches.of(32);
    private static final Distance ROBOT_LENGTH = Inches.of(32);
    private static final Distance BUMPER_HEIGHT = Inches.of(8);

    /**
     * When true the robot drives through fuel instead of shoving it aside.
     *
     * <p>FuelSim skips robot collision for any fuel above the registered bumper height, so
     * registering zero disables it entirely. Left off so the bumpers shove fuel around realistically;
     * set true if scattering a pile before the intake reaches it gets in the way of testing.
     */
    private static final boolean DRIVE_THROUGH_FUEL = false;

    /**
     * When true the robot drives through the field's ramps, trenches and other structures.
     *
     * <p>Those obstacles come from maple-sim, not FuelSim: the default 2026 arena registers rigid
     * bodies for them and the drivetrain physics collides with them. Swapping in ArenaEvergreen
     * gives a bare field with only the perimeter walls, so the robot can go anywhere inside the
     * field boundary. Set false for the real 2026 field layout.
     */
    private static final boolean DRIVE_THROUGH_FIELD_OBSTACLES = true;

    // Fuel must spawn above the bumpers or it collides with our own robot immediately.
    private static final Distance LAUNCH_HEIGHT = Inches.of(24);

    // Self-contained test shot, independent of the Shooter/Hood subsystems. The hub opening sits
    // 1.83 m up, so a shot needs real loft; the hood's current 3 degree binding is nearly flat and
    // cannot reach it at any speed.
    private static final LinearVelocity TEST_LAUNCH_VELOCITY = MetersPerSecond.of(12);
    private static final Angle TEST_HOOD_ANGLE = Degrees.of(55);

    // Auto-aim. How far above the funnel rim the solved arc passes. Higher means a steeper shot
    // that crosses FuelSim's 1.83 m entry plane closer to the hub centre, so raise this if shots
    // are drifting outside the 0.56 m entry radius. Swept 1-10 m: 0.15 leaves ~0.14 m of margin,
    // 0.30 leaves ~0.21 m.
    private static final double SHOT_CLEARANCE_ABOVE_FUNNEL_M = 0.30;
    private static final int SHOT_SOLVER_ITERATIONS = 3;

    // Resolution of the predicted flight path drawn in AdvantageScope.
    private static final int TRAJECTORY_SAMPLES = 60;
    private static final double TRAJECTORY_STEP_SECONDS = 0.04;

    /** How much fuel the robot can hold. Intaking stops here; launching requires at least one. */
    private static final int FUEL_CAPACITY = 5;

    /** Fuel currently carried. Incremented by the intake callback, decremented on launch. */
    private int fuelStored = 0;
    
    

    private final TunableController joystick = new TunableController(0);
          private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity
                    private double MaxAngularRatealighn = RotationsPerSecond.of(10).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

    private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed


    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.2).withRotationalDeadband(MaxAngularRate * 0.2) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.Velocity); // Use open-loop control for drive motors

    private final SwerveRequest.FieldCentricFacingAngle aim = new SwerveRequest.FieldCentricFacingAngle()
            .withDeadband(MaxSpeed * 0.2).withRotationalDeadband(MaxAngularRate * 0.1)
            .withMaxAbsRotationalRate(MaxAngularRatealighn)
            .withDriveRequestType(DriveRequestType.Velocity)
            .withHeadingPID(10, 0.0, 0.2);

  public RobotContainer() {

    switch (Constants.currentMode) {
            case REAL:
                // Real robot, instantiate hardware IO implementations
                driveSub = new Drive(
                        new GyroIOPigeon2(),
                        new ModuleIOTalonFXReal(TunerConstants.FrontLeft),
                        new ModuleIOTalonFXReal(TunerConstants.FrontRight),
                        new ModuleIOTalonFXReal(TunerConstants.BackLeft),
                        new ModuleIOTalonFXReal(TunerConstants.BackRight),
                        (pose) -> {});
                this.visionpose = new Vision(
                        driveSub,
                        new VisionIOPhotonVision("LeftCam", robotToLeftCam)
                       );

                break;
            case SIM:
                // Sim robot, instantiate physics sim IO implementations

                // Must happen before the first getInstance() call, which creates the default arena.
                if (DRIVE_THROUGH_FIELD_OBSTACLES) {
                    // true keeps the perimeter walls, so the robot still can't leave the field.
                    SimulatedArena.overrideInstance(new ArenaEvergreen(true));
                }

                driveSimulation = new SwerveDriveSimulation(Drive.mapleSimConfig, new Pose2d(3, 3, new Rotation2d()));
                SimulatedArena.getInstance().addDriveTrainSimulation(driveSimulation);
                driveSub = new Drive(
                        new GyroIOSim(driveSimulation.getGyroSimulation()),
                        new ModuleIOTalonFXSim(
                                TunerConstants.FrontLeft, driveSimulation.getModules()[0]),
                        new ModuleIOTalonFXSim(
                                TunerConstants.FrontRight, driveSimulation.getModules()[1]),
                        new ModuleIOTalonFXSim(
                                TunerConstants.BackLeft, driveSimulation.getModules()[2]),
                        new ModuleIOTalonFXSim(
                                TunerConstants.BackRight, driveSimulation.getModules()[3]),
                        driveSimulation::setSimulationWorldPose);
                // TODO(vision-sim): the two simulated PhotonVision cameras cost ~0.12s per loop
                // (6x the 0.02s budget), which made the whole sim stutter. Stubbed out to free up
                // loop time for the fuel simulation. Restore by swapping these back in:
                //     new VisionIOPhotonVisionSim(
                //             "camera0Name", robotToLeftCam, driveSimulation::getSimulatedDriveTrainPose),
                //     new VisionIOPhotonVisionSim(
                //             "camera1Name", robotToLeftCam, driveSimulation::getSimulatedDriveTrainPose)
                visionpose = new Vision(driveSub, new VisionIO() {}, new VisionIO() {});

                break;

            default:
                // Replayed robot, disable IO implementations
                driveSub = new Drive(
                        new GyroIO() {},
                        new ModuleIO() {},
                        new ModuleIO() {},
                        new ModuleIO() {},
                        new ModuleIO() {},
                        (pose) -> {});
                visionpose = new Vision(driveSub, new VisionIO() {}, new VisionIO() {});

                break;
        }

    // TODO(turret): re-enable once Turret compiles
    // turret = new Turret(visionpose);

    configureFuelSim();
        

    configureBindings();
    
    if( RobotBase.isSimulation()) {
      // In simulation, reset pose to origin on start
      driveSub.setPose(new Pose2d(3,3,new Rotation2d()));
    }



//Suryansh
    NamedCommands.registerCommand("Shoot_noTime", Commands.run(() -> {shooter.shoot(32.0); hood.moveToAngle(3);}));
    NamedCommands.registerCommand("Shoot", Commands.run(() -> {shooter.shoot(32.0); hood.moveToAngle(3);}).withTimeout(5));
    NamedCommands.registerCommand("Intake", Commands.run(()->{intake.startIntake();}));
    NamedCommands.registerCommand("IntakeJerk", Commands.run(()->intake.SuryanshStupidcmd()).withTimeout(5));
    NamedCommands.registerCommand("Stopshoot", Commands.run(()->shooter.setOff()));


//suryansh
    autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());
  

}

  private void configureBindings() {

    

driveSub.setDefaultCommand(DriveCommands.joystickDrive(
                driveSub, () -> -joystick.getLeftY(), () -> -joystick.getLeftX(), () -> -joystick.getRightX()));

joystick.rightTrigger(0.2).whileTrue(
    Commands.run(() -> {
        shooter.shoot(32.0);
        hood.moveToAngle(3);
    })).whileFalse(Commands.run(()-> {shooter.shoot(0); hood.moveToAngle(0);})); // Stop shooter and reset hood when trigger released
    
    joystick.leftTrigger(0.2).whileTrue(Commands.run(()->{intake.startIntake();
      
    
    })).whileFalse(Commands.run(()-> intake.goHome()));

            joystick.x().whileTrue(Commands.runOnce(()-> driveSub.setPose(new Pose2d(driveSub.getPose().getX(),driveSub.getPose().getY(),new Rotation2d())))); 
     
            joystick.a().onTrue(Commands.runOnce(() -> driveSub.zeroGyro()));

            // TODO(turret): re-enable once Turret compiles
            // joystick.b()
            //         .whileTrue(Commands.run(turret::trackVisionTarget, turret))
            //         .whileFalse(Commands.runOnce(turret::idle, turret));

            // B: fixed test shot (12 m/s at 55 degrees). Independent of Shooter/Hood, so it works
            // regardless of how those are tuned. Use this to verify the fuel simulation itself.
            joystick.b().onTrue(Commands.runOnce(this::launchTestFuel).ignoringDisable(true));

            // Y: live shot using the actual shooter velocity and hood angle. Hold the right trigger
            // first to spin up. Currently the hood binding commands 3 degrees, which is nearly
            // horizontal and will not reach the hub.
            joystick.y().onTrue(Commands.runOnce(this::launchFuel).ignoringDisable(true));

            // Right bumper: auto-aimed shot at our hub, solved from the current pose. Should score
            // from anywhere it returns a solution. Solution is logged under FuelSim/Shot/*.
            joystick.rightBumper().onTrue(Commands.runOnce(this::aimAndLaunch).ignoringDisable(true));

    
    //joystick.b().whileTrue(new SequentialCommandGroup(turretmove(), preshoot().withTimeout(0.7), SHOOT));
  }


  public Command getAutonomousCommand() {
         return autoChooser.get();
  }

  public void resetSimOnEnable() {
    if (!RobotBase.isSimulation()) {
      return;
    }
    driveSub.setPose(new Pose2d(3, 3, new Rotation2d()));
  }

  /**
   * Wires up the fuel simulation. Replaces the previous maple-sim game-piece setup
   * (RebuiltFuelOnField), which was defined but never actually called.
   *
   * <p>Fuel positions are published to NetworkTables at "/Fuel Simulation/Fuels" as an array of
   * Translation3d structs. Add that topic to a 3D Field tab in AdvantageScope as a game piece.
   */
  private void configureFuelSim() {
    if (!RobotBase.isSimulation()) {
      return;
    }

    // Hub scores are static and survive a sim restart within one JVM session.
    FuelSim.Hub.BLUE_HUB.resetScore();
    FuelSim.Hub.RED_HUB.resetScore();

    // FuelSim defaults to publishing at 10 Hz, which is fine for fuel sitting on the floor but far
    // too coarse for a shot: a ball at 12 m/s covers 1.2 m between frames, so a launch renders as a
    // few disconnected jumps and looks like the ball vanished. 50 Hz matches the robot loop and
    // makes flight paths readable in AdvantageScope.
    fuelSim.setLoggingFrequency(50);

    fuelSim.registerRobot(
        ROBOT_WIDTH,
        ROBOT_LENGTH,
        DRIVE_THROUGH_FUEL ? Meters.zero() : BUMPER_HEIGHT,
        driveSub::getPose,
        driveSub::getFieldSpeeds);

    // Robot-relative bounding box across the front of the frame, active while the intake is
    // deployed and we have room. Fuel entering this box is removed from the field and counted.
    fuelSim.registerIntake(
        ROBOT_LENGTH.div(2).minus(Inches.of(7)),
        ROBOT_LENGTH.div(2),
        ROBOT_WIDTH.div(2).unaryMinus(),
        ROBOT_WIDTH.div(2),
        () -> intake.inputs.isAtIntakePosition && fuelStored < FUEL_CAPACITY,
        this::onFuelIntaked);

    fuelSim.spawnStartingFuel();
    fuelSim.start();

    SmartDashboard.putData(
        Commands.runOnce(() -> {
              fuelSim.clearFuel();
              fuelSim.spawnStartingFuel();
              FuelSim.Hub.BLUE_HUB.resetScore();
              FuelSim.Hub.RED_HUB.resetScore();
              fuelStored = 0;
              Logger.recordOutput("FuelSim/FuelStored", fuelStored);
            })
            .withName("Reset Fuel")
            .ignoringDisable(true));
  }

  /**
   * Launches one fuel using the current shooter and hood state.
   *
   * <p>Turret yaw is hardcoded to 0 (straight ahead) because the Turret subsystem is disabled; see
   * the TODO(turret) notes above.
   */
  /** Called by FuelSim whenever the intake swallows a fuel. */
  private void onFuelIntaked() {
    fuelStored++;
    Logger.recordOutput("FuelSim/FuelStored", fuelStored);
  }

  /**
   * Consumes one stored fuel, returning false if the robot is empty.
   *
   * <p>FuelSim has no magazine of its own -- launchFuel will happily conjure fuel out of nothing --
   * so the robot code has to track ammo. This is what stops you shooting without intaking first.
   */
  private boolean consumeFuel() {
    if (fuelStored <= 0) {
      Logger.recordOutput("FuelSim/LaunchedWhileEmpty", true);
      return false;
    }

    fuelStored--;
    Logger.recordOutput("FuelSim/FuelStored", fuelStored);
    Logger.recordOutput("FuelSim/LaunchedWhileEmpty", false);
    return true;
  }

  private void launchFuel() {
    if (!RobotBase.isSimulation() || !consumeFuel()) {
      return;
    }

    fuelSim.launchFuel(
        MetersPerSecond.of(shooter.getLinearVelocity()),
        Degrees.of(hood.getTargetAngleDegrees()),
        Degrees.zero(),
        LAUNCH_HEIGHT);
  }

  /**
   * Launches one fuel with fixed velocity and angle, ignoring the Shooter and Hood entirely.
   *
   * <p>This exists so the fuel simulation can be exercised without depending on those subsystems
   * being tuned. Use this to answer "does FuelSim work"; use {@link #launchFuel()} to answer "is the
   * shooter tuned".
   */
  private void launchTestFuel() {
    if (!RobotBase.isSimulation() || !consumeFuel()) {
      return;
    }

    fuelSim.launchFuel(TEST_LAUNCH_VELOCITY, TEST_HOOD_ANGLE, Degrees.zero(), LAUNCH_HEIGHT);
  }

  /**
   * Solves for a shot into our alliance's hub from wherever the robot currently is, and launches it.
   *
   * <p>Uses {@link HubShotSolver} for the hood angle and exit velocity, and points the (virtual)
   * turret at the hub directly. Deliberately independent of the Turret, Hood, and Shooter
   * subsystems: this demonstrates that FuelSim's scoring works, not that our hardware is tuned.
   *
   * <p>Because {@code launchFuel} adds the robot's field-relative velocity to the fuel, both the
   * solver and the yaw calculation aim at where the hub will appear to be after the time of flight,
   * so shots taken while moving still land.
   */
  private void aimAndLaunch() {
    if (!RobotBase.isSimulation()) {
      return;
    }

    Pose2d robotPose = driveSub.getPose();

    // Target the NEAREST hub rather than the alliance hub. In sim the DS alliance station and the
    // spawn pose routinely disagree -- we start at (3, 3), the blue end, while the DS often reports
    // Red -- which aimed every shot at the far hub. For match-realistic behaviour this should key
    // off DriverStation.getAlliance() instead.
    Translation3d blueHub = Constants.FieldConstants.HUB_BLUE;
    Translation3d redHub = Constants.FieldConstants.HUB_RED;
    Translation3d hub =
        HubShotSolver.distanceToTargetM(robotPose, blueHub)
                <= HubShotSolver.distanceToTargetM(robotPose, redHub)
            ? blueHub
            : redHub;

    ChassisSpeeds fieldSpeeds = driveSub.getFieldSpeeds();

    HubShotSolver.Result shot = HubShotSolver.iterativeMovingShotFromFunnelClearance(
        robotPose,
        fieldSpeeds,
        hub,
        LAUNCH_HEIGHT.in(Meters),
        SHOT_CLEARANCE_ABOVE_FUNNEL_M,
        SHOT_SOLVER_ITERATIONS);

    if (shot == null) {
      // No physical solution -- usually too close to the hub, or geometry the solver can't reach.
      Logger.recordOutput("FuelSim/Shot/Valid", false);
      return;
    }

    // Aim at where the hub effectively is once the fuel inherits our velocity. With the robot
    // stationary this reduces to the hub itself.
    double distance = HubShotSolver.distanceToTargetM(robotPose, hub);
    double timeOfFlight =
        distance / (shot.velocityMps * Math.cos(Math.toRadians(shot.angleDeg)));
    Translation3d aimPoint = HubShotSolver.predictTargetPos(hub, fieldSpeeds, timeOfFlight);

    Rotation2d yaw = aimPoint
        .toTranslation2d()
        .minus(robotPose.getTranslation())
        .getAngle()
        .minus(robotPose.getRotation());

    Logger.recordOutput("FuelSim/Shot/Valid", true);
    Logger.recordOutput("FuelSim/Shot/DistanceM", distance);
    Logger.recordOutput("FuelSim/Shot/AngleDeg", shot.angleDeg);
    Logger.recordOutput("FuelSim/Shot/VelocityMps", shot.velocityMps);
    Logger.recordOutput("FuelSim/Shot/TurretYawDeg", yaw.getDegrees());
    Logger.recordOutput("FuelSim/Shot/TimeOfFlightSec", timeOfFlight);

    logShotTrajectory(robotPose, fieldSpeeds, shot.velocityMps, shot.angleDeg, yaw);

    fuelSim.launchFuel(
        MetersPerSecond.of(shot.velocityMps),
        Degrees.of(shot.angleDeg),
        yaw.getMeasure(),
        LAUNCH_HEIGHT);
  }

  /**
   * Publishes the predicted flight path of a shot as an array of Translation3d.
   *
   * <p>Drag "FuelSim/Shot/Trajectory" onto a 3D Field tab in AdvantageScope and set the object type
   * to Trajectory to draw it as a line. FuelSim runs with air resistance off, so the real flight is
   * a pure parabola and this prediction matches it exactly until the fuel hits something.
   *
   * <p>Mirrors the velocity decomposition in FuelSim.launchFuel, including the robot's own velocity
   * being added to the fuel.
   */
  private void logShotTrajectory(
      Pose2d robotPose,
      ChassisSpeeds fieldSpeeds,
      double velocityMps,
      double angleDeg,
      Rotation2d turretYaw) {
    double angleRad = Math.toRadians(angleDeg);
    double horizontal = velocityMps * Math.cos(angleRad);
    double vertical = velocityMps * Math.sin(angleRad);
    Rotation2d heading = robotPose.getRotation().plus(turretYaw);

    double vx = horizontal * heading.getCos() + fieldSpeeds.vxMetersPerSecond;
    double vy = horizontal * heading.getSin() + fieldSpeeds.vyMetersPerSecond;
    double vz = vertical;

    double x0 = robotPose.getX();
    double y0 = robotPose.getY();
    double z0 = LAUNCH_HEIGHT.in(Meters);

    ArrayList<Translation3d> path = new ArrayList<>();
    for (int i = 0; i <= TRAJECTORY_SAMPLES; i++) {
      double t = i * TRAJECTORY_STEP_SECONDS;
      double z = z0 + vz * t - 0.5 * 9.80665 * t * t;
      path.add(new Translation3d(x0 + vx * t, y0 + vy * t, z));
      if (z <= 0.0) {
        break;
      }
    }

    Logger.recordOutput("FuelSim/Shot/Trajectory", path.toArray(new Translation3d[0]));
  }

   public void resetSimulationField() {
        if (Constants.currentMode != Constants.Mode.SIM) return;

        driveSimulation.setSimulationWorldPose(new Pose2d(3, 3, new Rotation2d()));

        // ArenaEvergreen has no game pieces, and resetFieldForAuto logs an error if asked to place
        // any. Fuel is FuelSim's job regardless, so this is only needed on the real 2026 arena.
        if (!DRIVE_THROUGH_FIELD_OBSTACLES) {
            SimulatedArena.getInstance().resetFieldForAuto();
        }

        fuelSim.clearFuel();
        fuelSim.spawnStartingFuel();
        fuelStored = 0;
    }

}

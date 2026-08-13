
package frc.robot;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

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
   

   
    public final FuelSim fuelSim = new FuelSim();

  
    private static final Distance ROBOT_WIDTH = Inches.of(32);
    private static final Distance ROBOT_LENGTH = Inches.of(32);
    private static final Distance BUMPER_HEIGHT = Inches.of(8);


    private static final boolean DRIVE_THROUGH_FUEL = false;

   
    private static final boolean DRIVE_THROUGH_FIELD_OBSTACLES = true;

    
    private static final Distance LAUNCH_HEIGHT = Inches.of(24);

   
    private static final LinearVelocity TEST_LAUNCH_VELOCITY = MetersPerSecond.of(12);
    private static final Angle TEST_HOOD_ANGLE = Degrees.of(55);

    
    
    private enum HubTarget {
        
        BLUE,
        RED,
        NEAREST
    }

    
    private static final HubTarget AIM_TARGET = HubTarget.BLUE; // Change to BLUE/RED/NEAREST

    private static final double SHOT_CLEARANCE_ABOVE_FUNNEL_M = 0.30;
    private static final int SHOT_SOLVER_ITERATIONS = 3;

   
    private static final int TRAJECTORY_SAMPLES = 60;
    private static final double TRAJECTORY_STEP_SECONDS = 0.04;

    
    private static final int FUEL_CAPACITY = 5;


    private static final boolean UNLIMITED_FUEL = true;

    
    private static final boolean SPAWN_STARTING_FUEL = false;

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
    
                if (DRIVE_THROUGH_FIELD_OBSTACLES) {
                    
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
                
                visionpose = new Vision(driveSub, new VisionIO() {}, new VisionIO() {});

                break;

            default:
                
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

    

    configureFuelSim();
        

    configureBindings();
    
    if( RobotBase.isSimulation()) {
      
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

           // b and y button controls r broken; they dont shoot fuel properly. Use right bumper for auto-aim/shoot
            //joystick.b().onTrue(Commands.runOnce(this::launchTestFuel).ignoringDisable(true));

            
            //joystick.y().onTrue(Commands.runOnce(this::launchFuel).ignoringDisable(true));

            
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


  private void configureFuelSim() {
    if (!RobotBase.isSimulation()) {
      return;
    }

   
    FuelSim.Hub.BLUE_HUB.resetScore();
    FuelSim.Hub.RED_HUB.resetScore();

    
    fuelSim.setLoggingFrequency(50);

    fuelSim.registerRobot(
        ROBOT_WIDTH,
        ROBOT_LENGTH,
        DRIVE_THROUGH_FUEL ? Meters.zero() : BUMPER_HEIGHT,
        driveSub::getPose,
        driveSub::getFieldSpeeds);

    
   
    fuelSim.registerIntake(
        ROBOT_LENGTH.div(2).minus(Inches.of(4)),
        ROBOT_LENGTH.div(2).plus(Inches.of(8)),
        ROBOT_WIDTH.div(2).unaryMinus(),
        ROBOT_WIDTH.div(2),
        () -> intake.inputs.isAtIntakePosition && fuelStored < FUEL_CAPACITY,
        this::onFuelIntaked);

    if (SPAWN_STARTING_FUEL) {
      fuelSim.spawnStartingFuel();
    }
    fuelSim.start();

    Logger.recordOutput("FuelSim/FuelStored", fuelStored);

    SmartDashboard.putData(
        Commands.runOnce(() -> {
              fuelSim.clearFuel();
              if (SPAWN_STARTING_FUEL) {
                fuelSim.spawnStartingFuel();
              }
              FuelSim.Hub.BLUE_HUB.resetScore();
              FuelSim.Hub.RED_HUB.resetScore();
              fuelStored = 0;
              Logger.recordOutput("FuelSim/FuelStored", fuelStored);
            })
            .withName("Reset Fuel")
            .ignoringDisable(true));
  }

  
  private void onFuelIntaked() {
    fuelStored++;
    Logger.recordOutput("FuelSim/FuelStored", fuelStored);
  }

  
  private boolean consumeFuel() {
    if (UNLIMITED_FUEL) {
      Logger.recordOutput("FuelSim/LaunchedWhileEmpty", false);
      return true;
    }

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

  
  private void launchTestFuel() {
    if (!RobotBase.isSimulation() || !consumeFuel()) {
      return;
    }

    fuelSim.launchFuel(TEST_LAUNCH_VELOCITY, TEST_HOOD_ANGLE, Degrees.zero(), LAUNCH_HEIGHT);
  }

  
  private void aimAndLaunch() {
    if (!RobotBase.isSimulation()) {
      return;
    }

    Pose2d robotPose = driveSub.getPose();

    // shoots at the closest hub, lwk need to change ts to shoot at one hub
    Translation3d blueHub = Constants.FieldConstants.HUB_BLUE;
    Translation3d redHub = Constants.FieldConstants.HUB_RED;
    Translation3d hub;
    switch (AIM_TARGET) {
      case BLUE:
        hub = blueHub;
        break;
      case RED:
        hub = redHub;
        break;
      default:
        hub = HubShotSolver.distanceToTargetM(robotPose, blueHub)
                <= HubShotSolver.distanceToTargetM(robotPose, redHub)
            ? blueHub
            : redHub;
        break;
    }

    ChassisSpeeds fieldSpeeds = driveSub.getFieldSpeeds();

    HubShotSolver.Result shot = HubShotSolver.iterativeMovingShotFromFunnelClearance(
        robotPose,
        fieldSpeeds,
        hub,
        LAUNCH_HEIGHT.in(Meters),
        SHOT_CLEARANCE_ABOVE_FUNNEL_M,
        SHOT_SOLVER_ITERATIONS);

    if (shot == null) {
      
      Logger.recordOutput("FuelSim/Shot/Valid", false);
      return;
    }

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

       
        if (!DRIVE_THROUGH_FIELD_OBSTACLES) {
            SimulatedArena.getInstance().resetFieldForAuto();
        }

        fuelSim.clearFuel();
        if (SPAWN_STARTING_FUEL) {
            fuelSim.spawnStartingFuel();
        }
        fuelStored = 0;
    }

}

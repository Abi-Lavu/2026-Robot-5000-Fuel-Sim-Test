// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Inches;
import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import org.ironmaple.simulation.SimulatedArena;
import org.ironmaple.simulation.drivesims.SwerveDriveSimulation;
import org.ironmaple.simulation.seasonspecific.rebuilt2026.RebuiltFuelOnField;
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
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ParallelDeadlineGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.commands.DriveCommands;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.Hood.Hood;
import frc.robot.subsystems.Intake.Intake;
import frc.robot.subsystems.Turret.Turret;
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
    private final Turret turret;
    
    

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
                visionpose = new Vision(
                        driveSub,
                        new VisionIOPhotonVisionSim(
                                "camera0Name", robotToLeftCam, driveSimulation::getSimulatedDriveTrainPose),
                        new VisionIOPhotonVisionSim(
                                "camera1Name", robotToLeftCam, driveSimulation::getSimulatedDriveTrainPose));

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

    turret = new Turret(visionpose);
        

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

            joystick.b()
                    .whileTrue(Commands.run(turret::trackVisionTarget, turret))
                    .whileFalse(Commands.runOnce(turret::idle, turret));

    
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

  private void spawnFuelCluster(int count) {
    if (!RobotBase.isSimulation()) {
      return;
    }

    Translation2d center = new Translation2d(8.27, 4.035);
    double spreadMeters = 0.6;

    for (int i = 0; i < count; i++) {
      double angle = Math.random() * Math.PI * 2.0;
      double radius = Math.sqrt(Math.random()) * spreadMeters;
      Translation2d offset = new Translation2d(radius * Math.cos(angle), radius * Math.sin(angle));
      SimulatedArena.getInstance().addGamePiece(new RebuiltFuelOnField(center.plus(offset)));
    }
  }

  private void clearSimGamePieces() {
    if (!RobotBase.isSimulation()) {
      return;
    }

    SimulatedArena.getInstance().clearGamePieces();
  }

  private void spawnFuelShot() {
  }

   public void resetSimulationField() {
        if (Constants.currentMode != Constants.Mode.SIM) return;

        driveSimulation.setSimulationWorldPose(new Pose2d(3, 3, new Rotation2d()));
        SimulatedArena.getInstance().resetFieldForAuto();
    }

}

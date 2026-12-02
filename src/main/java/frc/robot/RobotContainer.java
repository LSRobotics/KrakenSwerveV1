// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

import com.pathplanner.lib.auto.AutoBuilder;
//import com.pathplanner.lib.auto.NamedCommands;

import frc.robot.Constants.OperatorConstants;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;


public class RobotContainer {
    private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

    /* Setting up bindings for necessary control of the swerve drive platform */
    private final SwerveRequest.FieldCentric driveCenter = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.Velocity);
    private final SwerveRequest.FieldCentric driveFL = new SwerveRequest.FieldCentric().withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1).withDriveRequestType(DriveRequestType.Velocity).withCenterOfRotation(new Translation2d(TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY));
    private final SwerveRequest.FieldCentric driveFR = new SwerveRequest.FieldCentric().withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1).withDriveRequestType(DriveRequestType.Velocity).withCenterOfRotation(new Translation2d(TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY));
    private final SwerveRequest.FieldCentric driveBL = new SwerveRequest.FieldCentric().withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1).withDriveRequestType(DriveRequestType.Velocity).withCenterOfRotation(new Translation2d(TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY));
    private final SwerveRequest.FieldCentric driveBR = new SwerveRequest.FieldCentric().withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1).withDriveRequestType(DriveRequestType.Velocity).withCenterOfRotation(new Translation2d(TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY));
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();

    private final Telemetry logger = new Telemetry(MaxSpeed);

    private final CommandXboxController m_OperatorXboxController = new CommandXboxController(OperatorConstants.kOperatorControllerPort);
    private final CommandXboxController m_driverCommandXboxController = new CommandXboxController(OperatorConstants.kDriverControllerPort);
 
    private final SendableChooser<Command> autoChooser; // bjb for pathplanner 
    private boolean frontSelected = true;

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();  

   
  
    public RobotContainer() {
        autoChooser = AutoBuilder.buildAutoChooser();
        SmartDashboard.putData("Auton Chooser", autoChooser);

        configureBindings();
    }

    private void configureSwerveBindings(){
        drivetrain.setDefaultCommand(
            drivetrain.applyRequest(() ->
                driveCenter.withVelocityX(-m_driverCommandXboxController.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                        .withVelocityY(-m_driverCommandXboxController.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                        .withRotationalRate(-m_driverCommandXboxController.getRightX() * MaxAngularRate) // Drive counterclockwise with negative X (left)
                )
            );
        
        m_driverCommandXboxController.leftTrigger(0.5)
            .and(m_driverCommandXboxController.rightTrigger(0.5).negate())
            .whileTrue(drivetrain.applyRequest(() ->
                (frontSelected ? driveFL : driveBL)
                    .withVelocityX(-m_driverCommandXboxController.getLeftY() * MaxSpeed)
                    .withVelocityY(-m_driverCommandXboxController.getLeftX() * MaxSpeed)
                    .withRotationalRate(-m_driverCommandXboxController.getRightX() * MaxAngularRate)
            ));

        m_driverCommandXboxController.rightTrigger(0.5)
            .and(m_driverCommandXboxController.leftTrigger(0.5).negate())
            .whileTrue(drivetrain.applyRequest(() ->
                (frontSelected ? driveFR : driveBR)
                    .withVelocityX(-m_driverCommandXboxController.getLeftY() * MaxSpeed)
                    .withVelocityY(-m_driverCommandXboxController.getLeftX() * MaxSpeed)
                    .withRotationalRate(-m_driverCommandXboxController.getRightX() * MaxAngularRate)
            ));

        m_driverCommandXboxController.leftBumper().onTrue(
            Commands.runOnce(() -> frontSelected = !frontSelected)
        );
        
        RobotModeTriggers.disabled().whileTrue(drivetrain.applyRequest(() -> new SwerveRequest.Idle()).ignoringDisable(true));
        
        m_driverCommandXboxController.b().whileTrue(drivetrain.applyRequest(() -> point.withModuleDirection(new Rotation2d(-m_driverCommandXboxController.getLeftY(), -m_driverCommandXboxController.getLeftX()))));
        
        m_driverCommandXboxController.back().and(m_driverCommandXboxController.y()).whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
        m_driverCommandXboxController.back().and(m_driverCommandXboxController.x()).whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
        m_driverCommandXboxController.start().and(m_driverCommandXboxController.y()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
        m_driverCommandXboxController.start().and(m_driverCommandXboxController.x()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));

        m_driverCommandXboxController.rightBumper().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

        drivetrain.registerTelemetry(logger::telemeterize);
    }

    private void configureBindings() {
        configureSwerveBindings();
    }

    public void periodic(){
        SmartDashboard.putString("Front Selected", frontSelected ? "Front" : "Back");
    }

    public Command getAutonomousCommand() {
         return autoChooser.getSelected();
    }
}

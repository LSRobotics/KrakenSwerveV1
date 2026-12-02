package frc.robot.commands;

import static edu.wpi.first.units.Units.Meters;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.MetersPerSecondPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;

import java.util.function.Supplier;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModule.SteerRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class OrbitCommand extends Command {

    private final CommandSwerveDrivetrain m_Swerve;

    private final Supplier<LinearVelocity> tangentVSupplier;
    private final Supplier<Distance> radiusSupplier;

    private final Translation2d center;
    private final boolean headingLock;

    private final SwerveRequest.FieldCentric request = new SwerveRequest.FieldCentric().withDriveRequestType(DriveRequestType.OpenLoopVoltage).withSteerRequestType(SteerRequestType.Position);
    private final SwerveRequest.Idle idleRequest = new SwerveRequest.Idle();

    private final PIDController radiusController = new PIDController(1, 0d, 0d);

    private final PIDController headingController = new PIDController(.5, 0d, 0.01);

    public static final LinearAcceleration MAX_CENTRIPETAL_ACCELERATION = MetersPerSecondPerSecond.of(1.0);
    public static final LinearVelocity MAX_RADIAL_VELOCITY = MetersPerSecond.of(.3);
    public static final AngularVelocity MAX_ANGULAR_VELOCITY = RadiansPerSecond.of(.75);
    public static final LinearVelocity MAX_TANGENTIAL_VELOCITY = MetersPerSecond.of(.3); // meters/s

    public OrbitCommand(CommandSwerveDrivetrain m_Swerve, Supplier<LinearVelocity> tangentVSupplier, Supplier<Distance> radiusSupplier, Translation2d center, boolean headingLock) {
        this.m_Swerve = m_Swerve;
        this.tangentVSupplier = tangentVSupplier;
        this.radiusSupplier = radiusSupplier;
        this.center = center;
        this.headingLock=headingLock;

        radiusController.setTolerance(0.02);

        headingController.enableContinuousInput(-Math.PI, Math.PI);

        addRequirements(m_Swerve);
    }

    public OrbitCommand(CommandSwerveDrivetrain m_Swerve, Supplier<LinearVelocity> tangentVSupplier, Translation2d center, boolean headingLock) {
        this.m_Swerve = m_Swerve;
        this.tangentVSupplier = tangentVSupplier;
        this.radiusSupplier = ()->Meters.of(Math.hypot(center.getX() - m_Swerve.getState().Pose.getX(), center.getY() - m_Swerve.getState().Pose.getY()));
        this.center = center;
        this.headingLock=headingLock;

        radiusController.setTolerance(0.02);

        headingController.enableContinuousInput(-Math.PI, Math.PI);

        addRequirements(m_Swerve);
    }

    @Override
    public void initialize() {
        radiusController.reset();
        headingController.reset();
    }

    @Override
    public void execute() {
        Pose2d pose = m_Swerve.getState().Pose;

        Translation2d robotPosition = pose.getTranslation();

        Translation2d radial = robotPosition.minus(center); //radial vector

        double currentRadius = radial.getNorm();

        if (currentRadius < 0.05) {
            m_Swerve.setControl(idleRequest);
            return;
        }

        Translation2d radialUnit = radial.div(currentRadius);

        Translation2d tangentUnit = new Translation2d( // rot pi/2 to get tangent
            -radialUnit.getY(),
            radialUnit.getX()
        );

        double targetRadius =radiusSupplier.get().in(Units.Meters);

        double requestedVelocity= tangentVSupplier.get().in(Units.MetersPerSecond);

        double maxOrbitVelocity = Math.sqrt(MAX_CENTRIPETAL_ACCELERATION.in(MetersPerSecondPerSecond) * Math.max(targetRadius, 0.0)); // from v^2/r = a

        double tangentialVelocity = MathUtil.clamp(requestedVelocity, -maxOrbitVelocity, maxOrbitVelocity);

        double radialVelocity = radiusController.calculate(currentRadius, targetRadius);// mantain radius

        radialVelocity = MathUtil.clamp( radialVelocity, -MAX_RADIAL_VELOCITY.in(MetersPerSecond), MAX_RADIAL_VELOCITY.in(MetersPerSecond));

        Translation2d velocity = tangentUnit.times(tangentialVelocity).plus(radialUnit.times(radialVelocity)); //combine radial and tangential velocities multiply unit vector by mag
        double omega;
        if (headingLock){
            double targetHeading = Math.atan2(center.getY() - robotPosition.getY(), center.getX() - robotPosition.getX()); //face center

            omega = headingController.calculate(pose.getRotation().getRadians(), targetHeading);

            omega = MathUtil.clamp(omega, -MAX_ANGULAR_VELOCITY.in(RadiansPerSecond), MAX_ANGULAR_VELOCITY.in(RadiansPerSecond));
        }
        else{
            omega=0;
        }
        m_Swerve.setControl(request.withVelocityX(velocity.getX()).withVelocityY(velocity.getY()).withRotationalRate(omega));
    }

    @Override
    public void end(boolean interrupted) {
        m_Swerve.setControl(idleRequest);
    }
}


package frc.robot.commands;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveRequest;
import frc.robot.subsystems.CommandSwerveDrivetrain;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj2.command.Command;


public class CoR extends Command {

    private final CommandSwerveDrivetrain m_Swerve;
    private final Supplier<ChassisSpeeds> speedsSupplier;
    private final DoubleSupplier omegaSupplier;
    private final Supplier<Translation2d> centerOfRotationSupplier;
    private final CoRRequest request;


    public CoR(CommandSwerveDrivetrain m_Swerve, Translation2d[] moduleLocations, Supplier<ChassisSpeeds> speedsSupplier, DoubleSupplier omegaSupplier, Supplier<Translation2d> centerOfRotationSupplier, double maxWheelSpeed) {
        this.m_Swerve = m_Swerve;
        this.speedsSupplier = speedsSupplier; // from origin of bot (not CoR)
        this.omegaSupplier = omegaSupplier;
        this.centerOfRotationSupplier = centerOfRotationSupplier;

        this.request = new CoRRequest(moduleLocations, maxWheelSpeed);

        addRequirements(m_Swerve);
    }

    @Override
    public void execute() {
        ChassisSpeeds speeds = speedsSupplier.get();
        double omega = omegaSupplier.getAsDouble();
        Translation2d centerOfRotation = centerOfRotationSupplier.get();

        m_Swerve.setControl(request.withSpeeds(speeds, omega, centerOfRotation));
    }

    @Override
    public void end(boolean interrupted) {
        m_Swerve.setControl(new SwerveRequest.RobotCentric().withVelocityX(0).withVelocityY(0).withRotationalRate(0));
    }

    private static class CoRRequest implements SwerveRequest {

        private final Translation2d[] moduleLocations;
        private final double maxWheelSpeed;

        private ChassisSpeeds speeds = new ChassisSpeeds();
        private double omega = 0.0;
        private Translation2d centerOfRotation = new Translation2d();

        private CoRRequest(Translation2d[] moduleLocations, double maxWheelSpeed) {
            this.moduleLocations = moduleLocations.clone();
            this.maxWheelSpeed = maxWheelSpeed;
        }

        public CoRRequest withSpeeds(ChassisSpeeds speeds, double omega, Translation2d centerOfRotation) {
            this.speeds = speeds;
            this.omega = omega;
            this.centerOfRotation = centerOfRotation;

            return this;
        }

        @Override
        public StatusCode apply(SwerveDrivetrain.SwerveControlParameters parameters, SwerveModule<?, ?, ?>... modulesToApply) {
            if (modulesToApply.length != moduleLocations.length) {
                return StatusCode.InvalidParamValue;
            }

            SwerveModuleState[] states = new SwerveModuleState[modulesToApply.length];

            double maxObservedSpeed = 0.0;

            for (int i = 0; i < modulesToApply.length; i++) { //IK on eahc module

                Translation2d module = moduleLocations[i];

                double rx = module.getX() - centerOfRotation.getX(); //position relative to cor
                double ry = module.getY() - centerOfRotation.getY();

                double vx = speeds.vxMetersPerSecond - omega * ry; // v=omega * r
                double vy = speeds.vyMetersPerSecond + omega * rx;

                double wheelSpeed = Math.hypot(vx, vy); //magnitude of v vector

                Rotation2d wheelAngle = new Rotation2d(vx, vy); // gives angle of v vector

                states[i] = new SwerveModuleState(wheelSpeed, wheelAngle);
                states[i].optimize(modulesToApply[i].getCurrentState().angle);

                maxObservedSpeed = Math.max(maxObservedSpeed, wheelSpeed); // for normalization of wheel speeds
            }

            double scale = 1.0; //factor

            if (maxObservedSpeed > maxWheelSpeed) {
                scale = maxWheelSpeed / maxObservedSpeed;
            }

            for (int i = 0; i < modulesToApply.length; i++) {
                SwerveModule.ModuleRequest moduleRequest = new SwerveModule.ModuleRequest();

                moduleRequest.State = new SwerveModuleState(states[i].speedMetersPerSecond * scale, states[i].angle);

                moduleRequest.DriveRequest = SwerveModule.DriveRequestType.Velocity;
                moduleRequest.SteerRequest = SwerveModule.SteerRequestType.Position;

                modulesToApply[i].apply(moduleRequest);
            }

            return StatusCode.OK;
        }
    }
}

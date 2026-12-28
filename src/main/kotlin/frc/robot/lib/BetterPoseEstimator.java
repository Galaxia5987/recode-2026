// Copyright (c) 2025-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.lib;

import static frc.robot.subsystems.drive.Drive.getModuleTranslations;

import java.util.*;
import org.wpilib.math.geometry.*;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

// Taken from 6238 Mechanical Advantage
public class BetterPoseEstimator {
    private static final double poseBufferSizeSec = 2.0;
    private static final Matrix<N3, N1> odometryStateStdDevs =
            new Matrix<>(VecBuilder.fill(0.3, 0.3, 0.01));

    // Until the pose is reset, assume the robot faces away from a blue driver.
    private static final Pose2d INITIAL_POSE = new Pose2d(Translation2d.ZERO, Rotation2d.PI);

    private Pose2d odometryPose = INITIAL_POSE;
    private Pose2d estimatedPose = INITIAL_POSE;

    private final TimeInterpolatableBuffer<Pose2d> poseBuffer =
            TimeInterpolatableBuffer.createBuffer(poseBufferSizeSec);
    private final TimeInterpolatableBuffer<Rotation3d> rotationBuffer =
            TimeInterpolatableBuffer.createBuffer(poseBufferSizeSec);

    // OPTIMIZATION: Store Q std devs as primitives instead of a Matrix to avoid EJML lookups
    private final double qStdDevX;
    private final double qStdDevY;
    private final double qStdDevTheta;

    private final SwerveDriveKinematics kinematics;
    private SwerveModulePosition[] lastWheelPositions =
            new SwerveModulePosition[] {
                new SwerveModulePosition(),
                new SwerveModulePosition(),
                new SwerveModulePosition(),
                new SwerveModulePosition()
            };
    private Rotation2d gyroOffset = INITIAL_POSE.getRotation();

    private ChassisVelocities robotVelocity = new ChassisVelocities();
    private ChassisVelocities robotSetpointVelocity = new ChassisVelocities();

    private static BetterPoseEstimator instance;

    public static BetterPoseEstimator getInstance() {
        if (instance == null) instance = new BetterPoseEstimator();
        return instance;
    }

    private BetterPoseEstimator() {
        qStdDevX = Math.pow(odometryStateStdDevs.get(0, 0), 2);
        qStdDevY = Math.pow(odometryStateStdDevs.get(1, 0), 2);
        qStdDevTheta = Math.pow(odometryStateStdDevs.get(2, 0), 2);

        kinematics = new SwerveDriveKinematics(getModuleTranslations());
    }

    public ChassisVelocities getRobotVelocity() {
        return robotVelocity;
    }

    public void setRobotVelocity(ChassisVelocities robotVelocity) {
        this.robotVelocity = robotVelocity;
    }

    public ChassisVelocities getRobotSetpointVelocity() {
        return robotSetpointVelocity;
    }

    public void setRobotSetpointVelocity(ChassisVelocities robotSetpointVelocity) {
        this.robotSetpointVelocity = robotSetpointVelocity;
    }

    public Pose2d getOdometryPose() {
        return odometryPose;
    }

    public void setOdometryPose(Pose2d odometryPose) {
        this.odometryPose = odometryPose;
    }

    public Pose2d getEstimatedPose() {
        return estimatedPose;
    }

    public void setEstimatedPose(Pose2d estimatedPose) {
        this.estimatedPose = estimatedPose;
    }

    public void resetPose(Pose2d pose) {
        gyroOffset = pose.getRotation().minus(odometryPose.getRotation().minus(gyroOffset));
        estimatedPose = pose;
        odometryPose = pose;
        poseBuffer.clear();
    }

    public Rotation2d getRotation() {
        return estimatedPose.getRotation();
    }

    public ChassisVelocities getFieldVelocity() {
        return robotVelocity.toFieldRelative(getRotation());
    }

    public ChassisVelocities getFieldSetpointVelocity() {
        return robotSetpointVelocity.toFieldRelative(getRotation());
    }

    private static Twist2d logPoses(Pose2d start, Pose2d end) {
        final var transform = end.relativeTo(start);
        final var dtheta = transform.getRotation().getRadians();
        final var halfDtheta = dtheta / 2.0;

        final var cosMinusOne = transform.getRotation().getCos() - 1;

        double halfThetaByTanOfHalfDtheta;
        if (Math.abs(cosMinusOne) < 1E-9) {
            halfThetaByTanOfHalfDtheta = 1.0 - 1.0 / 12.0 * dtheta * dtheta;
        } else {
            halfThetaByTanOfHalfDtheta =
                    -(halfDtheta * transform.getRotation().getSin()) / cosMinusOne;
        }

        Translation2d translationPart =
                transform
                        .getTranslation()
                        .rotateBy(new Rotation2d(halfThetaByTanOfHalfDtheta, -halfDtheta))
                        .times(Math.hypot(halfThetaByTanOfHalfDtheta, halfDtheta));

        return new Twist2d(translationPart.getX(), translationPart.getY(), dtheta);
    }

    public void addOdometryObservation(OdometryObservation observation) {
        Twist2d twist = kinematics.toTwist2d(lastWheelPositions, observation.wheelPositions());
        lastWheelPositions = observation.wheelPositions();
        Pose2d lastOdometryPose = odometryPose;
        odometryPose = odometryPose.plus(twist.exp());

        if (observation.yaw() != null) {
            Rotation2d angle = observation.yaw().plus(gyroOffset);
            odometryPose = new Pose2d(odometryPose.getTranslation(), angle);
        }

        poseBuffer.addSample(observation.timestamp(), odometryPose);

        if (observation.roll() != null
                && observation.pitch() != null
                && observation.yaw() != null) {
            rotationBuffer.addSample(
                    observation.timestamp(),
                    new Rotation3d(
                            observation.roll().getRadians(),
                            observation.pitch().getRadians(),
                            observation.yaw().getRadians()));
        }

        Twist2d finalTwist = logPoses(lastOdometryPose, odometryPose);
        estimatedPose = estimatedPose.plus(finalTwist.exp());
    }

    public void addVisionObservation(VisionObservation observation) {
        try {
            if (poseBuffer.getInternalBuffer().lastKey() - poseBufferSizeSec
                    > observation.timestamp()) {
                return;
            }
        } catch (NoSuchElementException ex) {
            return;
        }

        Optional<Pose2d> sampleOpt = poseBuffer.getSample(observation.timestamp());
        if (sampleOpt.isEmpty()) return;
        Pose2d sample = sampleOpt.get();

        Transform2d sampleToOdometryTransform = new Transform2d(sample, odometryPose);
        Transform2d odometryToSampleTransform = new Transform2d(odometryPose, sample);
        Pose2d estimateAtTime = estimatedPose.plus(odometryToSampleTransform);

        double r0 = observation.xStdDev() * observation.xStdDev();
        double r1 = observation.yStdDev() * observation.yStdDev();
        double r2 = observation.thetaStdDev() * observation.thetaStdDev();

        double k0 = (qStdDevX == 0.0) ? 0.0 : qStdDevX / (qStdDevX + Math.sqrt(qStdDevX * r0));
        double k1 = (qStdDevY == 0.0) ? 0.0 : qStdDevY / (qStdDevY + Math.sqrt(qStdDevY * r1));
        double k2 =
                (qStdDevTheta == 0.0)
                        ? 0.0
                        : qStdDevTheta / (qStdDevTheta + Math.sqrt(qStdDevTheta * r2));

        Transform2d transform =
                new Transform2d(estimateAtTime, observation.visionPose().toPose2d());

        // Apply the Kalman gain scalars directly
        Transform2d scaledTransform =
                new Transform2d(
                        transform.getX() * k0,
                        transform.getY() * k1,
                        Rotation2d.fromRadians(transform.getRotation().getRadians() * k2));

        estimatedPose = estimateAtTime.plus(scaledTransform).plus(sampleToOdometryTransform);
    }

    public Optional<Pose2d> getEstimatedPoseAtTimestamp(double timestamp) {
        Optional<Pose2d> oldOdometryPose = poseBuffer.getSample(timestamp);
        if (oldOdometryPose.isEmpty()) {
            return Optional.empty();
        }

        return Optional.of(
                estimatedPose.transformBy(new Transform2d(odometryPose, oldOdometryPose.get())));
    }

    public Optional<Rotation3d> getEstimatedRotation3dAtTimestamp(double timestamp) {
        return rotationBuffer.getSample(timestamp);
    }

    public record OdometryObservation(
            double timestamp,
            SwerveModulePosition[] wheelPositions,
            Rotation2d roll,
            Rotation2d pitch,
            Rotation2d yaw) {}

    public record VisionObservation(
            Pose3d visionPose,
            double timestamp,
            double xStdDev,
            double yStdDev,
            double thetaStdDev) {}
}

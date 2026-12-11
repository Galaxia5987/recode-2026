package frc.robot.lib;

import static frc.robot.subsystems.drive.Drive.ODOMETRY_FREQUENCY;
import static frc.robot.subsystems.drive.Drive.getModuleTranslations;

import java.util.Optional;
import org.wpilib.math.estimator.AngleStatistics;
import org.wpilib.math.estimator.ExtendedKalmanFilter;
import org.wpilib.math.estimator.KalmanFilterLatencyCompensator;
import org.wpilib.math.geometry.*;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N0;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.Nat;
import org.wpilib.math.util.StateSpaceUtil;

/**
 * Swerve pose estimator built on WPILib's {@link ExtendedKalmanFilter}.
 *
 * <ul>
 *   <li>State: field-relative {@code [x, y, theta]}.
 *   <li>Input: robot-relative velocity {@code [vx, vy, omega]}; vx and vy from the wheels, omega
 *       from the gyro. The filter integrates it, so this is the predict step.
 *   <li>No per-sample measurement (zero outputs). Vision poses are applied as global measurements
 *       through WPILib's {@link KalmanFilterLatencyCompensator}, which rewinds the filter to the
 *       frame's timestamp and replays the odometry since then.
 * </ul>
 *
 * <p>How the compensator is used: when it replays, it writes each step's state back <i>after</i>
 * that step's prediction, and on the next replay it predicts the first step again from that saved
 * state. If states were saved before prediction, every vision frame would apply one odometry step
 * twice (a 1.5 cm lead after 2 s at 1 m/s in the unit test). So states are saved after
 * prediction, and the replay's first step is given a near-zero length ({@link #REPLAY_START_DT})
 * so it adds no motion.
 */
public class EKFPoseEstimator {
    private static final double NOMINAL_DT = 1.0 / ODOMETRY_FREQUENCY;

    /** Length of the compensator's first replayed step; see the class comment. */
    private static final double REPLAY_START_DT = 1e-6;
    private static final double POSE_BUFFER_SIZE_SEC = 2.0;

    /** Continuous process noise: std dev growth per sqrt(second) for [x (m), y (m), theta (rad)]. */
    private static final Matrix<N3, N1> PROCESS_STD_DEVS = VecBuilder.fill(0.2, 0.2, 0.02);

    private static final Matrix<N3, N1> RESET_STD_DEVS = VecBuilder.fill(0.1, 0.1, 0.05);
    private static final Matrix<N3, N1> INITIAL_STD_DEVS = VecBuilder.fill(5.0, 5.0, Math.PI);

    private static final Matrix<N0, N1> NO_LOCAL_MEASUREMENT = new Matrix<>(Nat.N0(), Nat.N1());

    private final ExtendedKalmanFilter<N3, N3, N0> filter =
            new ExtendedKalmanFilter<>(
                    Nat.N3(),
                    Nat.N3(),
                    Nat.N0(),
                    EKFPoseEstimator::dynamics,
                    (x, u) -> NO_LOCAL_MEASUREMENT,
                    PROCESS_STD_DEVS,
                    NO_LOCAL_MEASUREMENT,
                    NOMINAL_DT);
    private final KalmanFilterLatencyCompensator<N3, N3, N0> latencyCompensator =
            newLatencyCompensator();

    private final SwerveDriveKinematics kinematics =
            new SwerveDriveKinematics(getModuleTranslations());
    private SwerveModulePosition[] lastWheelPositions =
            new SwerveModulePosition[] {
                new SwerveModulePosition(),
                new SwerveModulePosition(),
                new SwerveModulePosition(),
                new SwerveModulePosition()
            };
    private Rotation2d gyroOffset = Rotation2d.ZERO;
    private Pose2d odometryPose = Pose2d.ZERO;
    private double lastTimestamp = Double.NaN;

    private final TimeInterpolatableBuffer<Pose2d> poseBuffer =
            TimeInterpolatableBuffer.createBuffer(POSE_BUFFER_SIZE_SEC);
    private final TimeInterpolatableBuffer<Rotation3d> rotationBuffer =
            TimeInterpolatableBuffer.createBuffer(POSE_BUFFER_SIZE_SEC);

    private ChassisVelocities robotVelocity = new ChassisVelocities();
    private ChassisVelocities robotSetpointVelocity = new ChassisVelocities();

    private static EKFPoseEstimator instance;

    public static EKFPoseEstimator getInstance() {
        if (instance == null) instance = new EKFPoseEstimator();
        return instance;
    }

    private EKFPoseEstimator() {
        filter.setP(StateSpaceUtil.covarianceMatrix(Nat.N3(), INITIAL_STD_DEVS));
    }

    /** dx/dt: robot-relative velocity rotated into the field frame. */
    private static Matrix<N3, N1> dynamics(Matrix<N3, N1> x, Matrix<N3, N1> u) {
        double cos = Math.cos(x.get(2, 0));
        double sin = Math.sin(x.get(2, 0));
        return VecBuilder.fill(
                u.get(0, 0) * cos - u.get(1, 0) * sin,
                u.get(0, 0) * sin + u.get(1, 0) * cos,
                u.get(2, 0));
    }

    /**
     * WPILib only creates this class inside its own pose estimators, so its constructor is
     * package-private. Reflection lets us use it as is instead of copying it.
     */
    @SuppressWarnings("unchecked")
    private static KalmanFilterLatencyCompensator<N3, N3, N0> newLatencyCompensator() {
        try {
            var constructor = KalmanFilterLatencyCompensator.class.getDeclaredConstructor();
            constructor.setAccessible(true);
            return constructor.newInstance();
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException("Cannot create KalmanFilterLatencyCompensator", e);
        }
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

    public Pose2d getEstimatedPose() {
        return new Pose2d(
                filter.getXhat(0), filter.getXhat(1), Rotation2d.fromRadians(filter.getXhat(2)));
    }

    /** Standard deviations of the current estimate: [x (m), y (m), theta (rad)]. */
    public double[] getEstimatedStdDevs() {
        return new double[] {
            Math.sqrt(filter.getP(0, 0)), Math.sqrt(filter.getP(1, 1)), Math.sqrt(filter.getP(2, 2))
        };
    }

    public Rotation2d getRotation() {
        return getEstimatedPose().getRotation();
    }

    public ChassisVelocities getFieldVelocity() {
        return robotVelocity.toFieldRelative(getRotation());
    }

    public ChassisVelocities getFieldSetpointVelocity() {
        return robotSetpointVelocity.toFieldRelative(getRotation());
    }

    public void resetPose(Pose2d pose) {
        gyroOffset = pose.getRotation().minus(odometryPose.getRotation().minus(gyroOffset));
        odometryPose = pose;
        poseBuffer.clear();
        latencyCompensator.reset();

        filter.setXhat(VecBuilder.fill(pose.getX(), pose.getY(), pose.getRotation().getRadians()));
        filter.setP(StateSpaceUtil.covarianceMatrix(Nat.N3(), RESET_STD_DEVS));
    }

    public void addOdometryObservation(OdometryObservation observation) {
        Twist2d wheelTwist =
                kinematics.toTwist2d(lastWheelPositions, observation.wheelPositions());
        lastWheelPositions = observation.wheelPositions();
        Pose2d lastOdometryPose = odometryPose;
        odometryPose = odometryPose.plus(wheelTwist.exp());

        if (observation.yaw() != null) {
            odometryPose =
                    new Pose2d(odometryPose.getTranslation(), observation.yaw().plus(gyroOffset));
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

        double dt = observation.timestamp() - lastTimestamp;
        lastTimestamp = observation.timestamp();
        if (!(dt > 0)) return; // First sample, or a repeated timestamp

        // Gyro heading change if available (it replaced the odometry heading above), else wheels
        double dTheta = odometryPose.getRotation().minus(lastOdometryPose.getRotation()).getRadians();
        Matrix<N3, N1> u = VecBuilder.fill(wheelTwist.dx / dt, wheelTwist.dy / dt, dTheta / dt);

        filter.predict(u, dt);
        // Saved after predict, matching what the compensator writes back on replay
        latencyCompensator.addObserverState(filter, u, NO_LOCAL_MEASUREMENT, observation.timestamp());
    }

    public void addVisionObservation(VisionObservation observation) {
        Pose2d visionPose = observation.visionPose().toPose2d();
        // The EKF treats R as continuous-time and divides it by the last step's dt. The
        // compensator corrects right after a REPLAY_START_DT step, so this gives these std devs.
        Matrix<N3, N3> contR =
                StateSpaceUtil.covarianceMatrix(
                                Nat.N3(),
                                VecBuilder.fill(
                                        observation.xStdDev(),
                                        observation.yStdDev(),
                                        observation.thetaStdDev()))
                        .times(REPLAY_START_DT);

        latencyCompensator.applyPastGlobalMeasurement(
                Nat.N3(),
                filter,
                REPLAY_START_DT,
                VecBuilder.fill(
                        visionPose.getX(), visionPose.getY(), visionPose.getRotation().getRadians()),
                (u, y) ->
                        filter.correct(
                                Nat.N3(),
                                u,
                                y,
                                (x, u2) -> x,
                                contR,
                                AngleStatistics.angleResidual(2),
                                AngleStatistics.angleAdd(2)),
                observation.timestamp());
    }

    public Optional<Pose2d> getEstimatedPoseAtTimestamp(double timestamp) {
        return poseBuffer
                .getSample(timestamp)
                .map(
                        oldOdometryPose ->
                                getEstimatedPose()
                                        .transformBy(
                                                new Transform2d(odometryPose, oldOdometryPose)));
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

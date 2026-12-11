package frc.robot.lib;

import static frc.robot.subsystems.drive.Drive.getModuleTranslations;

import java.util.ArrayList;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.*;
import org.wpilib.math.interpolation.TimeInterpolatableBuffer;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;

/**
 * Extended Kalman Filter pose estimator for a swerve drive.
 *
 * <p>State: field-relative {@code [x, y, theta]} with a full 3x3 covariance.
 *
 * <ul>
 *   <li><b>Predict</b> – every odometry sample. The control input is the robot-relative motion
 *       measured by wheel odometry + gyro between two samples. Process noise grows with both the
 *       distance travelled and the elapsed time, so the filter stays responsive to vision even
 *       while the robot is stationary.
 *   <li><b>Update</b> – every vision observation, which measures the full pose directly (H = I).
 *       The update uses the Joseph form for numerical stability and wraps the heading innovation.
 *   <li><b>Latency compensation</b> – a short history of filter steps is kept. A vision
 *       observation is applied at the step matching its timestamp, then every later odometry step
 *       is re-predicted. Measurements are stored on their step, so out-of-order observations from
 *       several cameras are all kept when the history is replayed.
 * </ul>
 *
 * <p>Drop-in replacement for the previous {@code EKFPoseEstimator}: same public API.
 */
public class EKFPoseEstimator {
    // ---------------------------------------------------------------- Tuning
    private static final double HISTORY_SIZE_SEC = 2.0;

    /** Translation std dev added per meter driven (wheel slip / scrub). */
    private static final double TRANSLATION_STD_PER_METER = 0.05;

    /** Heading std dev added per radian turned (gyro scale error). */
    private static final double ROTATION_STD_PER_RADIAN = 0.01;

    /** Translation variance added per second regardless of motion (m^2 / s). */
    private static final double TRANSLATION_VAR_PER_SEC = 0.01;

    /** Heading variance added per second regardless of motion (rad^2 / s). */
    private static final double ROTATION_VAR_PER_SEC = 0.0001;

    /** Covariance after a pose reset. */
    private static final double RESET_TRANSLATION_STD = 0.1;

    private static final double RESET_ROTATION_STD = 0.05;

    /** Initial covariance before any reset (pose is unknown). */
    private static final double INITIAL_TRANSLATION_STD = 5.0;

    private static final double INITIAL_ROTATION_STD = Math.PI;

    /** Largest odometry period counted toward time-based process noise. */
    private static final double MAX_DT = 0.1;

    /**
     * Vision observations with a squared Mahalanobis distance above this are rejected. 3-DOF
     * chi-square: 16.27 = 99.9%. Infinite (off) by default so the filter can always recover from a
     * bad state; the value is logged so it can be tuned from logs.
     */
    private static final double MAHALANOBIS_GATE = Double.POSITIVE_INFINITY;

    private static final double MIN_VARIANCE = 1e-9;
    private static final double MAX_VARIANCE = 1e6;

    // ---------------------------------------------------------------- Odometry
    private Pose2d odometryPose = Pose2d.ZERO;

    private final TimeInterpolatableBuffer<Pose2d> poseBuffer =
            TimeInterpolatableBuffer.createBuffer(HISTORY_SIZE_SEC);
    private final TimeInterpolatableBuffer<Rotation3d> rotationBuffer =
            TimeInterpolatableBuffer.createBuffer(HISTORY_SIZE_SEC);

    private final SwerveDriveKinematics kinematics;
    private SwerveModulePosition[] lastWheelPositions =
            new SwerveModulePosition[] {
                new SwerveModulePosition(),
                new SwerveModulePosition(),
                new SwerveModulePosition(),
                new SwerveModulePosition()
            };
    private Rotation2d gyroOffset = Rotation2d.ZERO;
    private double lastOdometryTimestamp = Double.NaN;

    // ---------------------------------------------------------------- Filter state
    /** Current posterior state [x, y, theta]. */
    private final double[] state = new double[3];

    /** Current posterior covariance, row-major 3x3. */
    private final double[] covariance = new double[9];

    private Pose2d estimatedPose = Pose2d.ZERO;

    /** Filter steps, oldest first. */
    private final ArrayList<Step> history = new ArrayList<>();

    private ChassisVelocities robotVelocity = new ChassisVelocities();
    private ChassisVelocities robotSetpointVelocity = new ChassisVelocities();

    private static EKFPoseEstimator instance;

    public static EKFPoseEstimator getInstance() {
        if (instance == null) instance = new EKFPoseEstimator();
        return instance;
    }

    private EKFPoseEstimator() {
        kinematics = new SwerveDriveKinematics(getModuleTranslations());
        setDiagonal(
                covariance,
                INITIAL_TRANSLATION_STD * INITIAL_TRANSLATION_STD,
                INITIAL_TRANSLATION_STD * INITIAL_TRANSLATION_STD,
                INITIAL_ROTATION_STD * INITIAL_ROTATION_STD);
    }

    // ---------------------------------------------------------------- Getters / setters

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
        return estimatedPose;
    }

    /** Standard deviations of the current estimate: [x (m), y (m), theta (rad)]. */
    public double[] getEstimatedStdDevs() {
        return new double[] {
            Math.sqrt(covariance[0]), Math.sqrt(covariance[4]), Math.sqrt(covariance[8])
        };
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

    // ---------------------------------------------------------------- Reset

    public void resetPose(Pose2d pose) {
        gyroOffset = pose.getRotation().minus(odometryPose.getRotation().minus(gyroOffset));
        odometryPose = pose;
        poseBuffer.clear();
        history.clear();

        state[0] = pose.getX();
        state[1] = pose.getY();
        state[2] = pose.getRotation().getRadians();
        setDiagonal(
                covariance,
                RESET_TRANSLATION_STD * RESET_TRANSLATION_STD,
                RESET_TRANSLATION_STD * RESET_TRANSLATION_STD,
                RESET_ROTATION_STD * RESET_ROTATION_STD);
        estimatedPose = pose;
    }

    // ---------------------------------------------------------------- Predict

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

        // Robot-relative motion since the last sample (wheels for translation, gyro for heading)
        Pose2d delta = odometryPose.relativeTo(lastOdometryPose);
        double dx = delta.getX();
        double dy = delta.getY();
        double dTheta = delta.getRotation().getRadians();

        double dt =
                Double.isNaN(lastOdometryTimestamp)
                        ? 0.0
                        : clamp(observation.timestamp() - lastOdometryTimestamp, 0.0, MAX_DT);
        lastOdometryTimestamp = observation.timestamp();

        double translationStd = TRANSLATION_STD_PER_METER * Math.hypot(dx, dy);
        double rotationStd = ROTATION_STD_PER_RADIAN * Math.abs(dTheta);
        double qTranslation = translationStd * translationStd + TRANSLATION_VAR_PER_SEC * dt;
        double qRotation = rotationStd * rotationStd + ROTATION_VAR_PER_SEC * dt;

        Step step = new Step(observation.timestamp(), dx, dy, dTheta, qTranslation, qRotation);
        predict(state, covariance, step);
        step.storePrior(state, covariance);
        step.storePosterior(state, covariance);
        history.add(step);
        pruneHistory(observation.timestamp());

        updateEstimatedPose();
    }

    /**
     * EKF prediction. Motion model: the robot-relative delta (dx, dy, dTheta) is rotated into the
     * field frame by the current heading. Process noise is isotropic in translation, so it does
     * not need to be rotated.
     */
    private static void predict(double[] x, double[] p, Step u) {
        double cos = Math.cos(x[2]);
        double sin = Math.sin(x[2]);

        x[0] += cos * u.dx - sin * u.dy;
        x[1] += sin * u.dx + cos * u.dy;
        x[2] = wrapAngle(x[2] + u.dTheta);

        // F = [[1, 0, a], [0, 1, b], [0, 0, 1]]
        double a = -sin * u.dx - cos * u.dy;
        double b = cos * u.dx - sin * u.dy;

        // P' = F P F^T + Q, expanded for this sparse F
        double p00 = p[0], p01 = p[1], p02 = p[2];
        double p11 = p[4], p12 = p[5];
        double p22 = p[8];

        double n02 = p02 + a * p22;
        double n12 = p12 + b * p22;
        double n00 = p00 + 2 * a * p02 + a * a * p22 + u.qTranslation;
        double n11 = p11 + 2 * b * p12 + b * b * p22 + u.qTranslation;
        double n01 = p01 + a * p12 + b * p02 + a * b * p22;
        double n22 = p22 + u.qRotation;

        p[0] = n00;
        p[1] = n01;
        p[2] = n02;
        p[3] = n01;
        p[4] = n11;
        p[5] = n12;
        p[6] = n02;
        p[7] = n12;
        p[8] = n22;
    }

    // ---------------------------------------------------------------- Update

    public void addVisionObservation(VisionObservation observation) {
        if (history.isEmpty()) return;

        double timestamp = observation.timestamp();
        if (timestamp < history.get(0).timestamp) return; // Older than the kept history

        Pose2d visionPose = observation.visionPose().toPose2d();
        Measurement measurement =
                new Measurement(
                        visionPose.getX(),
                        visionPose.getY(),
                        visionPose.getRotation().getRadians(),
                        toVariance(observation.xStdDev()),
                        toVariance(observation.yStdDev()),
                        toVariance(observation.thetaStdDev()));

        int index = indexAtOrBefore(timestamp);
        Step step = history.get(index);

        // Correct a copy of the estimate at that time; also gives the gating distance
        double[] x = step.posteriorState.clone();
        double[] p = step.posteriorCovariance.clone();
        double mahalanobisSq = correct(x, p, measurement);
        Logger.recordOutput("PoseEstimator/VisionMahalanobisSq", mahalanobisSq);
        boolean accepted = mahalanobisSq <= MAHALANOBIS_GATE;
        Logger.recordOutput("PoseEstimator/VisionAccepted", accepted);
        if (!accepted) return;

        step.addMeasurement(measurement);

        if (index == history.size() - 1) {
            // Newest step: nothing to replay
            step.storePosterior(x, p);
        } else {
            replayFrom(index);
        }

        Step last = history.get(history.size() - 1);
        System.arraycopy(last.posteriorState, 0, state, 0, 3);
        System.arraycopy(last.posteriorCovariance, 0, covariance, 0, 9);
        updateEstimatedPose();
    }

    /** Recomputes steps {@code index..end} from the prior of {@code index}. */
    private void replayFrom(int index) {
        double[] x = new double[3];
        double[] p = new double[9];
        Step first = history.get(index);
        System.arraycopy(first.priorState, 0, x, 0, 3);
        System.arraycopy(first.priorCovariance, 0, p, 0, 9);

        for (int i = index; i < history.size(); i++) {
            Step step = history.get(i);
            if (i != index) {
                predict(x, p, step);
                step.storePrior(x, p);
            }
            if (step.measurements != null) {
                for (Measurement m : step.measurements) correct(x, p, m);
            }
            step.storePosterior(x, p);
        }
    }

    /**
     * EKF correction with H = I. Updates {@code x} and {@code p} in place and returns the squared
     * Mahalanobis distance of the innovation.
     */
    private static double correct(double[] x, double[] p, Measurement z) {
        double[] innovation = {z.x - x[0], z.y - x[1], wrapAngle(z.theta - x[2])};

        // S = P + R
        double[] s = p.clone();
        s[0] += z.varX;
        s[4] += z.varY;
        s[8] += z.varTheta;

        double[] sInv = invert3x3(s);
        if (sInv == null) return Double.POSITIVE_INFINITY;

        double mahalanobisSq = quadraticForm(innovation, sInv);

        // K = P S^-1
        double[] k = multiply(p, sInv);

        // x += K * innovation
        for (int r = 0; r < 3; r++) {
            x[r] +=
                    k[r * 3] * innovation[0]
                            + k[r * 3 + 1] * innovation[1]
                            + k[r * 3 + 2] * innovation[2];
        }
        x[2] = wrapAngle(x[2]);

        // Joseph form: P = (I - K) P (I - K)^T + K R K^T
        double[] iMinusK = new double[9];
        for (int i = 0; i < 9; i++) iMinusK[i] = -k[i];
        iMinusK[0] += 1;
        iMinusK[4] += 1;
        iMinusK[8] += 1;

        double[] first = multiply(multiply(iMinusK, p), transpose(iMinusK));
        double[] kr = new double[9];
        for (int r = 0; r < 3; r++) {
            kr[r * 3] = k[r * 3] * z.varX;
            kr[r * 3 + 1] = k[r * 3 + 1] * z.varY;
            kr[r * 3 + 2] = k[r * 3 + 2] * z.varTheta;
        }
        double[] second = multiply(kr, transpose(k));

        for (int i = 0; i < 9; i++) p[i] = first[i] + second[i];
        symmetrize(p);
        return mahalanobisSq;
    }

    // ---------------------------------------------------------------- Latency queries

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

    // ---------------------------------------------------------------- Helpers

    private void updateEstimatedPose() {
        estimatedPose = new Pose2d(state[0], state[1], Rotation2d.fromRadians(state[2]));
    }

    private void pruneHistory(double now) {
        int removeCount = 0;
        // Always keep at least one step so the newest vision observation has somewhere to go
        while (removeCount < history.size() - 1
                && history.get(removeCount).timestamp < now - HISTORY_SIZE_SEC) {
            removeCount++;
        }
        if (removeCount > 0) history.subList(0, removeCount).clear();
    }

    /** Index of the newest step with timestamp <= {@code timestamp}. Assumes it exists. */
    private int indexAtOrBefore(double timestamp) {
        int low = 0;
        int high = history.size() - 1;
        while (low < high) {
            int mid = (low + high + 1) >>> 1;
            if (history.get(mid).timestamp <= timestamp) {
                low = mid;
            } else {
                high = mid - 1;
            }
        }
        return low;
    }

    private static double toVariance(double stdDev) {
        if (!Double.isFinite(stdDev)) return MAX_VARIANCE;
        return clamp(stdDev * stdDev, MIN_VARIANCE, MAX_VARIANCE);
    }

    private static double wrapAngle(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private static void setDiagonal(double[] m, double d0, double d1, double d2) {
        java.util.Arrays.fill(m, 0.0);
        m[0] = d0;
        m[4] = d1;
        m[8] = d2;
    }

    private static double[] multiply(double[] a, double[] b) {
        double[] out = new double[9];
        for (int r = 0; r < 3; r++) {
            for (int c = 0; c < 3; c++) {
                out[r * 3 + c] =
                        a[r * 3] * b[c] + a[r * 3 + 1] * b[3 + c] + a[r * 3 + 2] * b[6 + c];
            }
        }
        return out;
    }

    private static double[] transpose(double[] m) {
        return new double[] {m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]};
    }

    private static void symmetrize(double[] m) {
        double m01 = 0.5 * (m[1] + m[3]);
        double m02 = 0.5 * (m[2] + m[6]);
        double m12 = 0.5 * (m[5] + m[7]);
        m[1] = m[3] = m01;
        m[2] = m[6] = m02;
        m[5] = m[7] = m12;
    }

    private static double quadraticForm(double[] v, double[] m) {
        double sum = 0.0;
        for (int r = 0; r < 3; r++) {
            for (int c = 0; c < 3; c++) {
                sum += v[r] * m[r * 3 + c] * v[c];
            }
        }
        return sum;
    }

    /** Returns null if the matrix is singular. */
    private static double[] invert3x3(double[] m) {
        double c00 = m[4] * m[8] - m[5] * m[7];
        double c01 = m[5] * m[6] - m[3] * m[8];
        double c02 = m[3] * m[7] - m[4] * m[6];
        double det = m[0] * c00 + m[1] * c01 + m[2] * c02;
        if (!Double.isFinite(det) || Math.abs(det) < 1e-18) return null;
        double invDet = 1.0 / det;
        return new double[] {
            c00 * invDet,
            (m[2] * m[7] - m[1] * m[8]) * invDet,
            (m[1] * m[5] - m[2] * m[4]) * invDet,
            c01 * invDet,
            (m[0] * m[8] - m[2] * m[6]) * invDet,
            (m[2] * m[3] - m[0] * m[5]) * invDet,
            c02 * invDet,
            (m[1] * m[6] - m[0] * m[7]) * invDet,
            (m[0] * m[4] - m[1] * m[3]) * invDet
        };
    }

    /** One odometry step: its control input, process noise, and the filter state around it. */
    private static final class Step {
        final double timestamp;
        final double dx, dy, dTheta;
        final double qTranslation, qRotation;

        final double[] priorState = new double[3];
        final double[] priorCovariance = new double[9];
        final double[] posteriorState = new double[3];
        final double[] posteriorCovariance = new double[9];

        ArrayList<Measurement> measurements;

        Step(
                double timestamp,
                double dx,
                double dy,
                double dTheta,
                double qTranslation,
                double qRotation) {
            this.timestamp = timestamp;
            this.dx = dx;
            this.dy = dy;
            this.dTheta = dTheta;
            this.qTranslation = qTranslation;
            this.qRotation = qRotation;
        }

        void storePrior(double[] x, double[] p) {
            System.arraycopy(x, 0, priorState, 0, 3);
            System.arraycopy(p, 0, priorCovariance, 0, 9);
        }

        void storePosterior(double[] x, double[] p) {
            System.arraycopy(x, 0, posteriorState, 0, 3);
            System.arraycopy(p, 0, posteriorCovariance, 0, 9);
        }

        void addMeasurement(Measurement m) {
            if (measurements == null) measurements = new ArrayList<>(2);
            measurements.add(m);
        }
    }

    private record Measurement(
            double x, double y, double theta, double varX, double varY, double varTheta) {}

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

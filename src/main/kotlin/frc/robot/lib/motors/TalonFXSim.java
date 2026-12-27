package frc.robot.lib.motors;

import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Rotation;

import com.ctre.phoenix6.controls.*;
import com.ctre.phoenix6.controls.compound.*;
import frc.robot.lib.math.differential.Derivative;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N2;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.LinearSystem;
import org.wpilib.units.Units;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

public class TalonFXSim extends SimMotor {

    private final Derivative acceleration = new Derivative();

    public TalonFXSim(
            LinearSystem<N2, N1, N2> model,
            int numMotors,
            double gearing,
            double conversionFactor,
            TalonType motorType) {
        super(model, TalonType.getDCMotor(motorType, numMotors), gearing, conversionFactor);
    }

    public TalonFXSim(
            DCMotor motor, double gearing, double jKgMetersSquared, double conversionFactor) {
        super(motor, jKgMetersSquared, gearing, conversionFactor);
    }

    public TalonFXSim(
            int numMotors,
            double gearing,
            double jKgMetersSquared,
            double conversionFactor,
            TalonType talonType) {
        super(
                TalonType.getDCMotor(talonType, numMotors),
                jKgMetersSquared,
                gearing,
                conversionFactor);
    }

    @Override
    public void update(double timestampSeconds) {
        super.update(timestampSeconds);

        acceleration.update(getVelocity().in(Units.RotationsPerSecond), timestampSeconds);
    }

    public void setControl(DutyCycleOut request) {
        setControl(new VoltageOut(request.Output * 12));
    }

    public void setControl(VoltageOut request) {
        voltageRequest = MotorSetpoint.simpleVoltage(request.Output);
    }

    public void setControl(PositionDutyCycle request) {
        setControl(new PositionVoltage(request.Position).withFeedForward(request.FeedForward * 12));
    }

    public void setControl(PositionVoltage request) {
        voltageRequest =
                () -> controller.calculate(getPosition(), request.Position) + request.FeedForward;
    }

    public void setControl(VelocityDutyCycle request) {
        setControl(new VelocityVoltage(request.Velocity).withFeedForward(request.FeedForward * 12));
    }

    public void setControl(VelocityVoltage request) {
        voltageRequest =
                () ->
                        controller.calculate(
                                        getVelocity().in(Units.RotationsPerSecond),
                                        request.Velocity)
                                + request.FeedForward;
    }

    public void setControl(MotionMagicDutyCycle request) {
        setControl(
                new MotionMagicVoltage(request.Position).withFeedForward(request.FeedForward * 12));
    }

    public void setControl(MotionMagicVoltage request) {
        voltageRequest =
                () ->
                        profiledController.calculate(getPosition(), request.Position)
                                + request.FeedForward;
    }

    public void setControl(VelocityTorqueCurrentFOC request) {
        voltageRequest =
                () ->
                        controller.calculate(
                                        getVelocity().in(Units.RotationsPerSecond),
                                        request.Velocity)
                                + (request.FeedForward * 12);
    }

    public void setControl(TorqueCurrentFOC request) {
        setControl(new VoltageOut(request.Output * 12));
    }

    public void setControl(PositionTorqueCurrentFOC request) {
        voltageRequest =
                () ->
                        controller.calculate(getPosition(), request.Position)
                                + request.FeedForward * 12;
    }

    public void setControl(MotionMagicTorqueCurrentFOC request) {
        voltageRequest =
                () ->
                        profiledController.calculate(getPosition(), request.Position)
                                + request.FeedForward * 12;
    }

    public void setControl(MotionMagicVelocityDutyCycle request) {
        voltageRequest =
                () ->
                        profiledController.calculate(
                                        getVelocity().in(Units.RotationsPerSecond),
                                        request.Velocity)
                                + request.FeedForward * 12;
    }

    public void setControl(MotionMagicVelocityTorqueCurrentFOC request) {
        voltageRequest =
                () ->
                        profiledController.calculate(
                                        getVelocity().in(Units.RotationsPerSecond),
                                        request.Velocity)
                                + request.FeedForward * 12;
    }

    public void setControl(ControlRequest request) {

        if (request instanceof DutyCycleOut reqDutyCycleOut) setControl(reqDutyCycleOut);
        else if (request instanceof Follower) return;
        else if (request instanceof TorqueCurrentFOC reqTorqueCurrentFOC)
            setControl(reqTorqueCurrentFOC);
        else if (request instanceof VoltageOut reqVoltageOut) setControl(reqVoltageOut);
        else if (request instanceof PositionDutyCycle reqPositionDutyCycle)
            setControl(reqPositionDutyCycle);
        else if (request instanceof PositionVoltage reqPositionVoltage)
            setControl(reqPositionVoltage);
        else if (request instanceof PositionTorqueCurrentFOC reqPositionTorqueCurrentFOC)
            setControl(reqPositionTorqueCurrentFOC);
        else if (request instanceof VelocityDutyCycle reqVelocityDutyCycle)
            setControl(reqVelocityDutyCycle);
        else if (request instanceof VelocityVoltage reqVelocityVoltage)
            setControl(reqVelocityVoltage);
        else if (request instanceof VelocityTorqueCurrentFOC reqVelocityTorqueCurrentFOC)
            setControl(reqVelocityTorqueCurrentFOC);
        else if (request instanceof MotionMagicDutyCycle reqMotionMagicDutyCycle)
            setControl(reqMotionMagicDutyCycle);
        else if (request instanceof MotionMagicVoltage reqMotionMagicVoltage)
            setControl(reqMotionMagicVoltage);
        else if (request instanceof MotionMagicTorqueCurrentFOC reqMotionMagicTorqueCurrentFOC)
            setControl(reqMotionMagicTorqueCurrentFOC);
        else if (request instanceof MotionMagicVelocityDutyCycle reqMotionMagicVelocityDutyCycle)
            setControl(reqMotionMagicVelocityDutyCycle);
        else if (request
                instanceof
                MotionMagicVelocityTorqueCurrentFOC reqMotionMagicVelocityTorqueCurrentFOC)
            setControl(reqMotionMagicVelocityTorqueCurrentFOC);
    }

    public AngularVelocity getVelocity() {
        return Units.Rotation.per(Units.Minutes)
                .of(motorSim.getAngularVelocity())
                .times(conversionFactor);
    }

    public double getPosition() {
        return Radians.of(motorSim.getAngularPosition()).in(Rotation) * conversionFactor;
    }

    public void resetInputs() {
        voltageRequest = MotorSetpoint.simpleVoltage(0);
        if (controller != null) controller.reset();
        if (profiledController != null) profiledController.reset(0);

        motorSim.setAngularVelocity(0);
        motorSim.setAngle(0);
        motorSim.setInputVoltage(0);
    }

    public double getAcceleration() {
        return acceleration.get();
    }

    public Current getAppliedCurrent() {
        // Positive when driving the motor in either direction, like Phoenix's stator current.
        return Units.Amps.of(
                motorSim.getMotorCurrent() * Math.signum(motorSim.getInputVoltage()));
    }

    public Voltage getAppliedVoltage() {
        return Units.Volts.of(motorSim.getInputVoltage());
    }
}

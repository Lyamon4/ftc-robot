package org.firstinspires.ftc.teamcode.robot;

import static org.firstinspires.ftc.teamcode.robot.RobotConfig.*;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * The flywheel (two motors on one wheel) and the hood. Speed and hood angle
 * come from the distance to the target through the table in RobotConfig.
 * Velocity is held by the hub's own controller (RUN_USING_ENCODER).
 */
public class Shooter {
    private final DcMotorEx a, b;
    private final Servo hood;
    private double targetRpm = 0;

    public Shooter(HardwareMap hw) {
        a = hw.tryGet(DcMotorEx.class, FLYWHEEL_A);
        b = hw.tryGet(DcMotorEx.class, FLYWHEEL_B);
        hood = hw.tryGet(Servo.class, HOOD);
        setup(a, FLYWHEEL_A_REVERSED);
        setup(b, FLYWHEEL_B_REVERSED);
    }

    private static void setup(DcMotorEx m, boolean reversed) {
        if (m == null) return;
        m.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        m.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F));
    }

    /** Spin for a shot from this far away (inches). */
    public void aimForDistance(double inches) {
        targetRpm = interpolate(SHOT_DISTANCE_IN, SHOT_RPM, inches);
        if (hood != null) hood.setPosition(interpolate(SHOT_DISTANCE_IN, SHOT_HOOD, inches));
    }

    public void stop() {
        targetRpm = 0;
    }

    /** Call every loop. */
    public void update() {
        double ticksPerSecond = targetRpm * FLYWHEEL_TICKS_PER_REV / 60.0;
        if (a != null) a.setVelocity(ticksPerSecond);
        if (b != null) b.setVelocity(ticksPerSecond);
    }

    public double rpm() {
        DcMotorEx m = a != null ? a : b;
        return m == null ? 0 : m.getVelocity() * 60.0 / FLYWHEEL_TICKS_PER_REV;
    }

    public double targetRpm() {
        return targetRpm;
    }

    public boolean atSpeed() {
        return targetRpm > 0 && Math.abs(rpm() - targetRpm) < FLYWHEEL_TOLERANCE_RPM;
    }

    /** Linear interpolation in a table, clamped at both ends. */
    static double interpolate(double[] xs, double[] ys, double x) {
        if (x <= xs[0]) return ys[0];
        for (int i = 1; i < xs.length; i++) {
            if (x <= xs[i]) {
                double t = (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
                return ys[i - 1] + t * (ys[i] - ys[i - 1]);
            }
        }
        return ys[ys.length - 1];
    }
}

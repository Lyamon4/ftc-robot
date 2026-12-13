package org.firstinspires.ftc.teamcode.robot;

import static org.firstinspires.ftc.teamcode.robot.RobotConfig.*;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Intake rollers, the transfer rollers up the curved channel, the gate in
 * front of the flywheel, and a ball counter.
 *
 * The counter adds one each time a ball passes the entrance sensor, and the
 * intake stops on its own at MAX_BALLS (rule G407). Without the sensor the
 * count is only what the code was told (e.g. 4 preloads).
 */
public class Intake {
    public enum Mode { OFF, INTAKE, FEED, EJECT }

    private final DcMotor intake, transfer;
    private final Servo gate;
    private final DistanceSensor sensor;
    private Mode mode = Mode.OFF;
    private int balls = 0;
    private boolean ballInFront = false;

    public Intake(HardwareMap hw) {
        intake = hw.tryGet(DcMotor.class, INTAKE);
        transfer = hw.tryGet(DcMotor.class, TRANSFER);
        gate = hw.tryGet(Servo.class, GATE);
        sensor = hw.tryGet(DistanceSensor.class, BALL_SENSOR);
        for (DcMotor m : new DcMotor[] {intake, transfer}) {
            if (m != null) m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    public void setMode(Mode m) {
        mode = m;
    }

    public Mode mode() {
        return mode;
    }

    public void setBalls(int n) {
        balls = n;
    }

    /** One ball left the robot through the flywheel. */
    public void shotFired() {
        balls = Math.max(0, balls - 1);
    }

    public int balls() {
        return balls;
    }

    public boolean full() {
        return balls >= MAX_BALLS;
    }

    public boolean hasSensor() {
        return sensor != null;
    }

    /** Call every loop. */
    public void update() {
        if (sensor != null) {
            boolean seen = sensor.getDistance(DistanceUnit.CM) < BALL_SENSOR_CM;
            if (seen && !ballInFront && mode == Mode.INTAKE) balls++;
            ballInFront = seen;
        }
        if (mode == Mode.INTAKE && full()) mode = Mode.OFF;

        double in = 0, up = 0;
        boolean open = false;
        switch (mode) {
            case INTAKE:
                in = INTAKE_POWER;
                up = TRANSFER_INTAKE_POWER;
                break;
            case FEED:
                up = TRANSFER_FEED_POWER;
                open = true;
                break;
            case EJECT:
                in = -INTAKE_POWER;
                up = -TRANSFER_INTAKE_POWER;
                break;
            default:
                break;
        }
        if (intake != null) intake.setPower(in);
        if (transfer != null) transfer.setPower(up);
        if (gate != null) gate.setPosition(open ? GATE_OPEN : GATE_CLOSED);
    }
}

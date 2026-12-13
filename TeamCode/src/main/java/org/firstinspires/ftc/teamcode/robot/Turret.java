package org.firstinspires.ftc.teamcode.robot;

import static org.firstinspires.ftc.teamcode.robot.RobotConfig.*;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * The turret: two Axon MAX servos turn the 80-tooth ring through a 1:1
 * overall gear train, so a servo position is directly a turret angle.
 *
 * It aims from odometry (where the robot is, where the target is) and, when
 * the Limelight sees the target's AprilTags, corrects with the camera's
 * horizontal error. Angles: degrees, counter-clockwise positive, 0 = robot front.
 */
public class Turret {
    private final Servo a, b;
    private double commandedDeg = 0;
    private double errorDeg = 180;

    public Turret(HardwareMap hw) {
        a = hw.tryGet(Servo.class, TURRET_A);
        b = hw.tryGet(Servo.class, TURRET_B);
    }

    /**
     * Point at a field position. {@code visionTx} is the Limelight's
     * horizontal angle to the target (degrees, + = target to the right),
     * or NaN when it sees nothing.
     */
    public void aim(Pose robot, double targetX, double targetY, double visionTx) {
        double bearing = Math.toDegrees(Math.atan2(targetY - robot.y(), targetX - robot.x()));
        double fromOdometry = wrap(bearing - Math.toDegrees(robot.heading()) - TURRET_MOUNT_OFFSET_DEG);
        double want;
        if (Double.isNaN(visionTx)) {
            want = fromOdometry;
            errorDeg = Math.abs(wrap(want - commandedDeg));
        } else {
            // The camera rides on the turret: tx is the remaining error.
            want = commandedDeg - TURRET_VISION_GAIN * visionTx;
            errorDeg = Math.abs(visionTx);
        }
        setAngle(want);
    }

    public void setAngle(double deg) {
        commandedDeg = Math.max(TURRET_MIN_DEG, Math.min(TURRET_MAX_DEG, deg));
        double pos = TURRET_CENTER_POSITION + commandedDeg / TURRET_SERVO_RANGE_DEG;
        pos = Math.max(0, Math.min(1, pos));
        if (a != null) a.setPosition(pos);
        if (b != null) b.setPosition(TURRET_B_REVERSED ? 1 - pos : pos);
    }

    public double angle() {
        return commandedDeg;
    }

    public double errorDeg() {
        return errorDeg;
    }

    public boolean onTarget() {
        return errorDeg < TURRET_TOLERANCE_DEG;
    }

    static double wrap(double deg) {
        while (deg > 180) deg -= 360;
        while (deg <= -180) deg += 360;
        return deg;
    }
}

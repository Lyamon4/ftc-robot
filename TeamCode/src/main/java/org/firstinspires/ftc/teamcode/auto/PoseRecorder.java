package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.List;

/**
 * Measures the field spots for {@link Field}.
 *
 * Put the robot in the bottom-left corner of the field (as seen from the
 * red alliance station, Pedro coordinates): back against the bottom wall,
 * left side against the left wall, facing up. Start, drive to a spot
 * (start position, shooting spot, garden ends, park), press A to record it.
 * Recorded spots stay on the Driver Station and in Panels.
 */
@Configurable
@TeleOp(name = "Pose Recorder", group = "Tools")
public class PoseRecorder extends OpMode {
    /** Half the robot's width and length, inches (Celestial base: ~12.5 x 14). */
    public static double HALF_WIDTH = 6.25, HALF_LENGTH = 7.0;
    public static double SPEED = 0.6;

    private Follower follower;
    private Dashboard dash;
    private final List<Pose> spots = new ArrayList<>();
    private boolean aWasDown = false;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        dash = new Dashboard(telemetry);
    }

    @Override
    public void start() {
        follower.setPose(new Pose(HALF_WIDTH, HALF_LENGTH, Math.PI / 2));
        follower.update();
    }

    @Override
    public void loop() {
        follower.update();
        ManualDrive.driveOrHold(follower,
                -gamepad1.left_stick_y * SPEED,
                -gamepad1.left_stick_x * SPEED,
                -gamepad1.right_stick_x * SPEED);
        Pose p = follower.pose();
        if (gamepad1.a && !aWasDown) spots.add(p);
        aWasDown = gamepad1.a;

        dash.robot(p, Dashboard.ROBOT);
        dash.line("Now", fmt(p));
        for (int i = 0; i < spots.size(); i++) {
            dash.line("Spot " + (i + 1), fmt(spots.get(i)));
            dash.dot(spots.get(i), 2, Dashboard.TARGET);
        }
        dash.update();
    }

    private static String fmt(Pose p) {
        return String.format("x %.1f  y %.1f  h %.0f°", p.x(), p.y(), Math.toDegrees(p.heading()));
    }
}

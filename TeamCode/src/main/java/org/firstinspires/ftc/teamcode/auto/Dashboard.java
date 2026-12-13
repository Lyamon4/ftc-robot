package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Panels dashboard: open http://192.168.43.1:8001 on a laptop connected to
 * the robot's Wi-Fi. The Field tab shows the robot, its path and the key
 * spots live; Telemetry shows the same lines as the Driver Station; graphs
 * can be built from any number line.
 *
 * Panels only draws for watching and tuning. Rule R704 forbids streaming
 * during matches, so keep the laptop disconnected when playing.
 */
public class Dashboard {
    public static final String ROBOT = "#3F51B5";
    public static final String PATH = "#4CAF50";
    public static final String PLAN = "#9E9E9E";
    public static final String TARGET = "#FF9800";
    public static final String RED = "#F44336";
    public static final String BLUE = "#2196F3";

    /** Robot drawn as a circle this wide (inches) with a heading line. */
    private static final double ROBOT_RADIUS = 8;

    private final FieldManager field = PanelsField.INSTANCE.getField();
    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
    private final Telemetry ds;

    public Dashboard(Telemetry driverStation) {
        ds = driverStation;
        field.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
    }

    public void robot(Pose p, String color) {
        if (p == null) return;
        field.setStyle(color, color, 1.5);
        field.moveCursor(p.x(), p.y());
        field.setFill("transparent");
        field.circle(ROBOT_RADIUS);
        field.moveCursor(p.x(), p.y());
        field.line(p.x() + ROBOT_RADIUS * Math.cos(p.heading()), p.y() + ROBOT_RADIUS * Math.sin(p.heading()));
    }

    /** A path, sampled along its length. */
    public void path(Path path, String color) {
        if (path == null) return;
        field.setStyle(color, color, 1.5);
        Pose prev = path.get(0);
        for (int i = 1; i <= 24; i++) {
            Pose next = path.get(i / 24.0);
            field.moveCursor(prev.x(), prev.y());
            field.line(next.x(), next.y());
            prev = next;
        }
    }

    /** A straight segment between two spots (for the planned route). */
    public void segment(Pose a, Pose b, String color) {
        field.setStyle(color, color, 1);
        field.moveCursor(a.x(), a.y());
        field.line(b.x(), b.y());
    }

    public void dot(Pose p, double radius, String color) {
        field.setStyle(color, color, 1);
        field.moveCursor(p.x(), p.y());
        field.circle(radius);
    }

    public void line(String key, Object value) {
        panels.addData(key, value);
        ds.addData(key, value);
    }

    /** Send this loop's drawing and telemetry. */
    public void update() {
        field.update();
        panels.update();
        ds.update();
    }
}

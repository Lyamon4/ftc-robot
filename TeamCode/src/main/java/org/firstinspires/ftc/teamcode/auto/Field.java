package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;

/**
 * Field positions for the autonomous, written for the RED alliance in Pedro
 * coordinates: inches, origin in the bottom-left corner, x to the right,
 * y up, heading counter-clockwise from +x. BLUE gets them mirrored.
 *
 * MEASURE THESE ON A REAL FIELD. The defaults are estimates from the game
 * manual's description. Easiest way: run the "Pose Recorder" TeleOp, drive
 * to each spot, press A, and copy the numbers here (or change them live in
 * Panels, Configurables tab).
 */
@Configurable
public class Field {
    public enum Alliance { RED, BLUE }

    /**
     * How BLUE relates to RED. ROTATE: the field is point-symmetric (the
     * gardens are in opposite corners). FLIP_X: mirrored left-right.
     */
    public static boolean MIRROR_BY_ROTATION = true;

    // Robot start: fully on our side, touching exactly 4 preloads, not in the loading zone.
    public static double START_X = 36, START_Y = 9, START_H = 90;
    // Where we stop to shoot: open floor with a clear view of our hive.
    public static double SHOOT_X = 48, SHOOT_Y = 48, SHOOT_H = 90;
    // Our GARDEN (4 POLLEN): drive along it with the intake down, start to end.
    public static double GARDEN_START_X = 18, GARDEN_START_Y = 110, GARDEN_START_H = 90;
    public static double GARDEN_END_X = 18, GARDEN_END_Y = 132, GARDEN_END_H = 90;
    // Park at least partly inside our LOADING ZONE (+5).
    public static double PARK_X = 60, PARK_Y = 10, PARK_H = 90;

    // The two cells of our hive (field position of each opening), and their tags.
    public static double CELL_1_X = 64, CELL_1_Y = 66;
    public static double CELL_2_X = 64, CELL_2_Y = 78;
    public static int[] RED_CELL_1_TAGS = {30, 31, 32, 33};
    public static int[] RED_CELL_2_TAGS = {34, 35, 36, 37};
    public static int[] BLUE_CELL_1_TAGS = {38, 39, 40, 41};
    public static int[] BLUE_CELL_2_TAGS = {42, 43, 44, 45};
    /** Which cell points up at the start of the match: 1 or 2. */
    public static int START_UP_CELL = 1;

    public static Pose start(Alliance a) {
        return pose(a, START_X, START_Y, START_H);
    }

    public static Pose shoot(Alliance a) {
        return pose(a, SHOOT_X, SHOOT_Y, SHOOT_H);
    }

    public static Pose gardenStart(Alliance a) {
        return pose(a, GARDEN_START_X, GARDEN_START_Y, GARDEN_START_H);
    }

    public static Pose gardenEnd(Alliance a) {
        return pose(a, GARDEN_END_X, GARDEN_END_Y, GARDEN_END_H);
    }

    public static Pose park(Alliance a) {
        return pose(a, PARK_X, PARK_Y, PARK_H);
    }

    /** Field position of a cell opening (index 0 or 1). */
    public static Pose cell(Alliance a, int index) {
        return index == 0 ? pose(a, CELL_1_X, CELL_1_Y, 0) : pose(a, CELL_2_X, CELL_2_Y, 0);
    }

    public static int[][] cellTags(Alliance a) {
        return a == Alliance.RED
                ? new int[][] {RED_CELL_1_TAGS, RED_CELL_2_TAGS}
                : new int[][] {BLUE_CELL_1_TAGS, BLUE_CELL_2_TAGS};
    }

    /** A red-side position (heading in degrees) for the given alliance. */
    static Pose pose(Alliance a, double x, double y, double headingDeg) {
        double h = Math.toRadians(headingDeg);
        if (a == Alliance.RED) return new Pose(x, y, h);
        if (MIRROR_BY_ROTATION) return new Pose(144 - x, 144 - y, h + Math.PI);
        return new Pose(144 - x, y, Math.PI - h);
    }
}

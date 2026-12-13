package org.firstinspires.ftc.teamcode.robot;

import static org.firstinspires.ftc.teamcode.robot.RobotConfig.*;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.List;

/**
 * Limelight 3A on the turret, pipeline 0 set up for AprilTags (36h11).
 *
 * Each HIVE cell carries a cluster of four tags (IDs 30-45). Our hive has two
 * cells and only the one pointing up can be scored in; it is the higher of
 * the two in the picture, so we aim at the cluster with the larger ty.
 */
public class Vision {
    private final Limelight3A ll;
    private int[][] cells = new int[0][];
    private double tx = Double.NaN;
    private int upCell = -1;
    private int seen = 0;

    public Vision(HardwareMap hw) {
        ll = hw.tryGet(Limelight3A.class, LIMELIGHT);
        if (ll != null) {
            ll.pipelineSwitch(LIMELIGHT_PIPELINE);
            ll.setPollRateHz(100);
            ll.start();
        }
    }

    /** The tag IDs of each cell of our hive. */
    public void setCells(int[]... cellTagIds) {
        cells = cellTagIds;
    }

    /** Call every loop. */
    public void update() {
        tx = Double.NaN;
        upCell = -1;
        seen = 0;
        if (ll == null) return;
        LLResult r = ll.getLatestResult();
        if (r == null || !r.isValid()) return;
        List<LLResultTypes.FiducialResult> tags = r.getFiducialResults();
        if (tags == null) return;
        double bestTy = Double.NEGATIVE_INFINITY;
        for (int c = 0; c < cells.length; c++) {
            double sx = 0, sy = 0;
            int n = 0;
            for (LLResultTypes.FiducialResult t : tags) {
                for (int id : cells[c]) {
                    if (t.getFiducialId() == id) {
                        sx += t.getTargetXDegrees();
                        sy += t.getTargetYDegrees();
                        n++;
                    }
                }
            }
            seen += n;
            if (n > 0 && sy / n > bestTy) {
                bestTy = sy / n;
                tx = sx / n;
                upCell = c;
            }
        }
    }

    /** Horizontal angle to the upward cell, degrees (+ = right); NaN if not seen. */
    public double tx() {
        return tx;
    }

    /** Index of the cell that looks upward, or -1 if no tags of ours are seen. */
    public int upCell() {
        return upCell;
    }

    public int tagsSeen() {
        return seen;
    }

    public boolean present() {
        return ll != null;
    }

    public void stop() {
        if (ll != null) ll.stop();
    }
}

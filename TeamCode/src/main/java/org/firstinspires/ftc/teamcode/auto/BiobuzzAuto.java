package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.line;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.auto.Field.Alliance;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.Shooter;
import org.firstinspires.ftc.teamcode.robot.Turret;
import org.firstinspires.ftc.teamcode.robot.Vision;

/**
 * BIOBUZZ autonomous, 30 s. Points: LEAVE 3 + PARK 5 + 20 per HIVE TIP.
 *
 *   1. drive to the shooting spot, flywheel spinning, turret aiming on the way
 *   2. fire the 4 preloaded POLLEN into the upward cell  -> tip #1 (20)
 *   3. sweep our GARDEN with the intake, stop at 4 balls (rule G407)
 *   4. come back, fire again                             -> tip #2 (20)
 *   5. park in the LOADING ZONE                          -> 3 + 5
 *
 * Whatever happens, PARK starts once PARK_RESERVE seconds are left, so the
 * 8 points (and the SWARM ranking point with a partner) are never lost.
 *
 * Init: gamepad 1 X = BLUE, B = RED. The choice shows on the Driver Station
 * and in Panels, with the planned route drawn on the field.
 */
@Configurable
@Autonomous(name = "BIOBUZZ Auto (Pedro)", group = "Auto", preselectTeleOp = "Mecanum TeleOp")
public class BiobuzzAuto extends OpMode {
    // ---- Timing (seconds), tunable live in Panels ----
    public static double AUTO_LENGTH = 30.0;
    /** Start parking when this little time is left. */
    public static double PARK_RESERVE = 3.5;
    /** Go for the second tip only if at least this much time is left. */
    public static double SECOND_CYCLE_MIN_TIME = 11.0;
    /** Wait this long at most for the flywheel and turret before firing anyway. */
    public static double AIM_TIMEOUT = 1.2;
    /** Keep collecting this long after the garden sweep ends if not yet full. */
    public static double COLLECT_EXTRA = 0.8;
    /** Path speed (0..1) while sweeping the garden, so the intake keeps up. */
    public static double COLLECT_SPEED = 0.45;
    public static int PRELOADS = 4;

    enum State { DRIVE_TO_SHOOT, AIM, FIRE, DRIVE_TO_GARDEN, COLLECT, PARK, DONE }

    private Follower follower;
    private Shooter shooter;
    private Turret turret;
    private Intake intake;
    private Vision vision;
    private Dashboard dash;

    private Alliance alliance = Alliance.RED;
    private State state = State.DRIVE_TO_SHOOT;
    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();
    private int cycle = 0;
    private int tips = 0;
    private int upCell = 0;
    private int ballsAtFire = 0;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        follower = Constants.create(hardwareMap);
        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);
        intake = new Intake(hardwareMap);
        vision = new Vision(hardwareMap);
        dash = new Dashboard(telemetry);
    }

    @Override
    public void init_loop() {
        if (gamepad1.x) alliance = Alliance.BLUE;
        if (gamepad1.b) alliance = Alliance.RED;
        dash.line("Alliance", alliance + "   (X = blue, B = red)");
        dash.line("Limelight", vision.present() ? "found" : "MISSING");
        dash.line("Ball sensor", intake.hasSensor() ? "found" : "missing: counting by time");
        dash.robot(Field.start(alliance), alliance == Alliance.RED ? Dashboard.RED : Dashboard.BLUE);
        drawPlan();
        dash.update();
    }

    @Override
    public void start() {
        matchTimer.reset();
        vision.setCells(Field.cellTags(alliance));
        upCell = Field.START_UP_CELL - 1;
        intake.setBalls(PRELOADS);
        Pose start = Field.start(alliance);
        follower.setPose(start);
        follower.update();
        goTo(Field.shoot(alliance));
        setState(State.DRIVE_TO_SHOOT);
    }

    @Override
    public void loop() {
        follower.update();
        vision.update();
        if (vision.upCell() >= 0) upCell = vision.upCell();

        // The turret and flywheel track the target the whole time, so the
        // robot is ready to fire the moment it arrives.
        Pose robot = follower.pose();
        Pose target = Field.cell(alliance, upCell);
        turret.aim(robot, target.x(), target.y(), vision.tx());
        if (state != State.PARK && state != State.DONE) {
            shooter.aimForDistance(Math.hypot(target.x() - robot.x(), target.y() - robot.y()));
        }

        double left = AUTO_LENGTH - matchTimer.seconds();
        if (left < PARK_RESERVE && state != State.PARK && state != State.DONE) {
            park();
        }

        switch (state) {
            case DRIVE_TO_SHOOT:
                if (!follower.isBusy()) setState(State.AIM);
                break;

            case AIM:
                if ((shooter.atSpeed() && turret.onTarget()) || stateTimer.seconds() > AIM_TIMEOUT) {
                    ballsAtFire = intake.balls();
                    intake.setMode(Intake.Mode.FEED);
                    setState(State.FIRE);
                }
                break;

            case FIRE: {
                // One ball per FEED_TIME_PER_BALL; with a sensor we could
                // also watch the channel empty.
                int fired = (int) (stateTimer.seconds() / RobotConfig.FEED_TIME_PER_BALL);
                while (ballsAtFire - intake.balls() < Math.min(fired, ballsAtFire)) intake.shotFired();
                if (intake.balls() == 0) {
                    intake.setMode(Intake.Mode.OFF);
                    if (ballsAtFire > 0) {
                        tips++;
                        upCell = 1 - upCell; // a tip brings the other cell up
                    }
                    cycle++;
                    if (cycle < 2 && left > SECOND_CYCLE_MIN_TIME) {
                        goTo(Field.gardenStart(alliance));
                        setState(State.DRIVE_TO_GARDEN);
                    } else {
                        park();
                    }
                }
                break;
            }

            case DRIVE_TO_GARDEN:
                if (!follower.isBusy()) {
                    intake.setMode(Intake.Mode.INTAKE);
                    Pose a = Field.gardenStart(alliance), b = Field.gardenEnd(alliance);
                    follower.follow(line(a, b).linear(a, b)
                            .with(Constants.foresightConfig.maxPathSpeed.at(COLLECT_SPEED)));
                    setState(State.COLLECT);
                }
                break;

            case COLLECT: {
                boolean sweptAndWaited = !follower.isBusy() && stateTimer.seconds() > COLLECT_EXTRA;
                if (intake.full() || sweptAndWaited) {
                    // Without a sensor we cannot count: assume the garden held 4.
                    if (!intake.hasSensor()) intake.setBalls(RobotConfig.MAX_BALLS);
                    intake.setMode(Intake.Mode.OFF);
                    if (intake.balls() > 0) {
                        goTo(Field.shoot(alliance));
                        setState(State.DRIVE_TO_SHOOT);
                    } else {
                        park(); // nothing picked up: take the sure points
                    }
                }
                break;
            }

            case PARK:
                if (!follower.isBusy()) {
                    shooter.stop();
                    intake.setMode(Intake.Mode.OFF);
                    setState(State.DONE);
                }
                break;

            case DONE:
                break;
        }

        intake.update();
        shooter.update();

        dash.robot(robot, Dashboard.ROBOT);
        dash.path(follower.currentPath(), Dashboard.PATH);
        dash.dot(target, 3, Dashboard.TARGET);
        drawPlan();
        dash.line("State", state + "   cycle " + cycle + "   tips " + tips);
        dash.line("Time left", String.format("%.1f s", left));
        dash.line("Pose", String.format("x %.1f  y %.1f  h %.0f°", robot.x(), robot.y(), Math.toDegrees(robot.heading())));
        dash.line("Flywheel", String.format("%.0f / %.0f rpm %s", shooter.rpm(), shooter.targetRpm(), shooter.atSpeed() ? "READY" : ""));
        dash.line("Turret", String.format("%.1f°  error %.1f°", turret.angle(), turret.errorDeg()));
        dash.line("Limelight", vision.tagsSeen() == 0 ? "no tags" : String.format("tx %.1f°  cell %d up", vision.tx(), vision.upCell() + 1));
        dash.line("Balls", intake.balls());
        dash.update();
    }

    @Override
    public void stop() {
        shooter.stop();
        shooter.update();
        intake.setMode(Intake.Mode.OFF);
        intake.update();
        vision.stop();
        follower.stop();
    }

    private void goTo(Pose target) {
        Pose from = follower.pose();
        Path path = line(from, target).linear(from, target);
        follower.follow(path);
    }

    private void park() {
        intake.setMode(Intake.Mode.OFF);
        goTo(Field.park(alliance));
        setState(State.PARK);
    }

    private void setState(State s) {
        state = s;
        stateTimer.reset();
    }

    /** The planned route in grey, so the drive team can check it before START. */
    private void drawPlan() {
        Pose start = Field.start(alliance), shoot = Field.shoot(alliance);
        Pose g0 = Field.gardenStart(alliance), g1 = Field.gardenEnd(alliance), park = Field.park(alliance);
        String c = alliance == Alliance.RED ? Dashboard.RED : Dashboard.BLUE;
        dash.segment(start, shoot, Dashboard.PLAN);
        dash.segment(shoot, g0, Dashboard.PLAN);
        dash.segment(g0, g1, c);
        dash.segment(g1, shoot, Dashboard.PLAN);
        dash.segment(shoot, park, Dashboard.PLAN);
        dash.dot(shoot, 4, c);
        dash.dot(park, 4, c);
        dash.dot(Field.cell(alliance, 0), 2.5, Dashboard.TARGET);
        dash.dot(Field.cell(alliance, 1), 2.5, Dashboard.TARGET);
    }
}

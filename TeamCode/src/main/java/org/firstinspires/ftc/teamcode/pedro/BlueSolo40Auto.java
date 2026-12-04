package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.*;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Timer;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@Autonomous(name = "BlueSolo40Auto")
public class BlueSolo40Auto extends OpMode {

    private Follower follower;
    private Timer pathTimer, opmodeTimer;

    // Robot Mechanisms
    private DcMotor intakemotor;
    private DcMotor shootmotor;
    private DcMotor gateMotor;
    private Servo ShooterSpinServo;

    // --- TUNE THESE POWERS & POSITIONS FOR YOUR ROBOT ---
    private static final double SHOOT_POWER = 0.85;
    private static final double INTAKE_POWER = 1.0;
    private static final double GATE_FEED_POWER = 0.8;
    private static final double SERVO_FIRE_POS = 0.8;
    private static final double SERVO_REST_POS = 0.2;
    private static final double SHOOT_WAIT_SECONDS = 1.5;

    private boolean actionStarted = false;

    public enum PathState {
        DRIVE_1_SPIN_START,
        DRIVE_2_TO_SCORE_1,
        SHOOT_1,
        DRIVE_3_RETURN_1,
        DRIVE_4_TO_STAGE_1,
        DRIVE_5_TO_SCORE_2,
        SHOOT_2,
        DRIVE_6_BACKUP_2,
        DRIVE_7_TO_BOTTOM_RIGHT,
        DRIVE_8_TO_BOTTOM_LEFT_STAGE,
        DRIVE_9_TO_BOTTOM_SCORE_1,
        SHOOT_3,
        DRIVE_10_BACKUP_SPIN,
        DRIVE_11_TO_AUDIENCE_STAGE,
        DRIVE_12_TO_AUDIENCE_FLOWER,
        SHOOT_4,
        DRIVE_13_BACKUP_AUDIENCE,
        DRIVE_14_SHIFT_SPIN,
        DRIVE_15_TO_BOTTOM_SCORE_2,
        SHOOT_5,
        DRIVE_16_BACKUP_FINAL,
        DRIVE_17_TO_PARK,
        DONE
    }

    private PathState pathState;

    // Pedro Pathing 3 PoseFactory (takes degrees directly!) [1.3.5]
    private final PoseFactory p = PoseFactory.degrees();

    private final Pose startPose = p.of(83.0, 133.5, 90);
    private final Pose pose1     = p.of(83.0, 133.5, 270);
    private final Pose pose2     = p.of(134.04233301122483, 133.5, 0);
    private final Pose pose3     = p.of(83.0, 133.5, 270);
    private final Pose pose4     = p.of(116.92290523866167, 94.21376444306203, 0);
    private final Pose pose5     = p.of(132.0429781368993, 94.16630899444607, 0);
    private final Pose pose6     = p.of(117.4534326404366, 94.45327962779905, 0);
    private final Pose pose7     = p.of(118.43773233744442, 21.746609718825674, 90);
    private final Pose pose8     = p.of(81.5, 21.79876294224124, 90);
    private final Pose pose9     = p.of(81.5, 8.0, 90);
    private final Pose pose10    = p.of(81.5494689309865, 21.68327067474428, 270);
    private final Pose pose11    = p.of(94.6273720449354, 21.710117617663236, 270);
    private final Pose pose12    = p.of(94.5709035145307, 9.20981346667929, 270);
    private final Pose pose13    = p.of(94.47756400181002, 21.567835674234473, 270);
    private final Pose pose14    = p.of(82.41907346316759, 21.29397507839748, 90);
    private final Pose pose15    = p.of(81.5, 7.17445315227853, 90);
    private final Pose pose16    = p.of(82.42956403150238, 15.56014057420094, 90);
    private final Pose pose17    = p.of(131.5276750376547, 51.03611859812696, 90);

    // Pedro Pathing 3 Path objects [1.2.1]
    private Path path1, path2, path3, path4, path5, path6, path7, path8, path9,
            path10, path11, path12, path13, path14, path15, path16, path17;

    public void buildPaths() {
        path1  = line(startPose, pose1).linear(p.of(0, 0, 270), pose1);
        path2  = line(pose1, pose2).linear(p.of(0, 0, 0), pose2);
        path3  = line(pose2, pose3).linear(pose2, pose3);
        path4  = line(pose3, pose4).linear(pose3, pose4);
        path5  = line(pose4, pose5).linear(pose4, pose5);
        path6  = line(pose5, pose6).linear(pose5, pose6);
        path7  = line(pose6, pose7).linear(pose6, pose7);
        path8  = line(pose7, pose8).linear(pose7, pose8);
        path9  = line(pose8, pose9).linear(pose8, pose9);
        path10 = line(pose9, pose10).linear(pose9, pose10);
        path11 = line(pose10, pose11).linear(pose10, pose11);
        path12 = line(pose11, pose12).linear(pose11, pose12);
        path13 = line(pose12, pose13).linear(pose12, pose13);
        path14 = line(pose13, pose14).linear(pose13, pose14);
        path15 = line(pose14, pose15).linear(pose14, pose15);
        path16 = line(pose15, pose16).linear(pose15, pose16);
        path17 = line(pose16, pose17).linear(pose16, pose17);
    }

    private void startShooting() {
        shootmotor.setPower(SHOOT_POWER);
        gateMotor.setPower(GATE_FEED_POWER);
        ShooterSpinServo.setPosition(SERVO_FIRE_POS);
    }

    private void stopFeeding() {
        gateMotor.setPower(0);
        ShooterSpinServo.setPosition(SERVO_REST_POS);
    }

    private void setIntake(double power) {
        intakemotor.setPower(power);
    }

    public void statePathUpdate() {
        switch (pathState) {
            case DRIVE_1_SPIN_START:
                follower.follow(path1);
                setPathState(PathState.DRIVE_2_TO_SCORE_1);
                break;

            case DRIVE_2_TO_SCORE_1:
                if (!follower.isBusy()) {
                    follower.follow(path2);
                    setPathState(PathState.SHOOT_1);
                }
                break;

            case SHOOT_1:
                if (!follower.isBusy()) {
                    if (!actionStarted) {
                        pathTimer.reset();
                        actionStarted = true;
                    }
                    startShooting();
                    if (pathTimer.seconds() > SHOOT_WAIT_SECONDS) {
                        stopFeeding();
                        follower.follow(path3);
                        setPathState(PathState.DRIVE_3_RETURN_1);
                    }
                }
                break;

            case DRIVE_3_RETURN_1:
                if (!follower.isBusy()) {
                    setIntake(INTAKE_POWER);
                    follower.follow(path4);
                    setPathState(PathState.DRIVE_4_TO_STAGE_1);
                }
                break;

            case DRIVE_4_TO_STAGE_1:
                if (!follower.isBusy()) {
                    follower.follow(path5);
                    setPathState(PathState.SHOOT_2);
                }
                break;

            case SHOOT_2:
                if (!follower.isBusy()) {
                    if (!actionStarted) {
                        pathTimer.reset();
                        actionStarted = true;
                    }
                    setIntake(0);
                    startShooting();
                    if (pathTimer.seconds() > SHOOT_WAIT_SECONDS) {
                        stopFeeding();
                        follower.follow(path6);
                        setPathState(PathState.DRIVE_6_BACKUP_2);
                    }
                }
                break;

            case DRIVE_6_BACKUP_2:
                if (!follower.isBusy()) {
                    follower.follow(path7);
                    setPathState(PathState.DRIVE_7_TO_BOTTOM_RIGHT);
                }
                break;

            case DRIVE_7_TO_BOTTOM_RIGHT:
                if (!follower.isBusy()) {
                    follower.follow(path8);
                    setPathState(PathState.DRIVE_8_TO_BOTTOM_LEFT_STAGE);
                }
                break;

            case DRIVE_8_TO_BOTTOM_LEFT_STAGE:
                if (!follower.isBusy()) {
                    setIntake(INTAKE_POWER);
                    follower.follow(path9);
                    setPathState(PathState.SHOOT_3);
                }
                break;

            case SHOOT_3:
                if (!follower.isBusy()) {
                    if (!actionStarted) {
                        pathTimer.reset();
                        actionStarted = true;
                    }
                    startShooting();
                    if (pathTimer.seconds() > SHOOT_WAIT_SECONDS) {
                        stopFeeding();
                        follower.follow(path10);
                        setPathState(PathState.DRIVE_10_BACKUP_SPIN);
                    }
                }
                break;

            case DRIVE_10_BACKUP_SPIN:
                if (!follower.isBusy()) {
                    follower.follow(path11);
                    setPathState(PathState.DRIVE_11_TO_AUDIENCE_STAGE);
                }
                break;

            case DRIVE_11_TO_AUDIENCE_STAGE:
                if (!follower.isBusy()) {
                    setIntake(INTAKE_POWER);
                    follower.follow(path12);
                    setPathState(PathState.SHOOT_4);
                }
                break;

            case SHOOT_4:
                if (!follower.isBusy()) {
                    if (!actionStarted) {
                        pathTimer.reset();
                        actionStarted = true;
                    }
                    startShooting();
                    if (pathTimer.seconds() > SHOOT_WAIT_SECONDS) {
                        stopFeeding();
                        follower.follow(path13);
                        setPathState(PathState.DRIVE_13_BACKUP_AUDIENCE);
                    }
                }
                break;

            case DRIVE_13_BACKUP_AUDIENCE:
                if (!follower.isBusy()) {
                    follower.follow(path14);
                    setPathState(PathState.DRIVE_14_SHIFT_SPIN);
                }
                break;

            case DRIVE_14_SHIFT_SPIN:
                if (!follower.isBusy()) {
                    setIntake(INTAKE_POWER);
                    follower.follow(path15);
                    setPathState(PathState.SHOOT_5);
                }
                break;

            case SHOOT_5:
                if (!follower.isBusy()) {
                    if (!actionStarted) {
                        pathTimer.reset();
                        actionStarted = true;
                    }
                    startShooting();
                    if (pathTimer.seconds() > SHOOT_WAIT_SECONDS) {
                        stopFeeding();
                        setIntake(0);
                        follower.follow(path16);
                        setPathState(PathState.DRIVE_16_BACKUP_FINAL);
                    }
                }
                break;

            case DRIVE_16_BACKUP_FINAL:
                if (!follower.isBusy()) {
                    follower.follow(path17);
                    setPathState(PathState.DONE);
                }
                break;

            case DONE:
                if (!follower.isBusy()) {
                    stopFeeding();
                    setIntake(0);
                    shootmotor.setPower(0);
                    telemetry.addLine("Done all paths");
                }
                break;

            default:
                telemetry.addLine("No state commanded");
                break;
        }
    }

    public void setPathState(PathState newState) {
        pathState = newState;
        pathTimer.reset();
        actionStarted = false;
    }

    @Override
    public void init() {
        pathState = PathState.DRIVE_1_SPIN_START;
        pathTimer = new Timer();
        opmodeTimer = new Timer();
        opmodeTimer.reset();

        // Pedro Pathing 3 uses Constants.create(hardwareMap) [1.3.5]
        follower = Constants.create(hardwareMap);

        intakemotor = hardwareMap.get(DcMotor.class, "intakemotor");
        shootmotor = hardwareMap.get(DcMotor.class, "shootmotor");
        gateMotor = hardwareMap.get(DcMotor.class, "gateMotor");
        ShooterSpinServo = hardwareMap.get(Servo.class, "ShooterSpinServo");

        intakemotor.setDirection(DcMotorSimple.Direction.FORWARD);
        shootmotor.setDirection(DcMotorSimple.Direction.FORWARD);
        gateMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        shootmotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        gateMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        ShooterSpinServo.setPosition(SERVO_REST_POS);

        buildPaths();
        follower.setPose(startPose);
        follower.update();
    }

    @Override
    public void start() {
        opmodeTimer.reset();
        shootmotor.setPower(SHOOT_POWER);
        setPathState(pathState);
    }

    @Override
    public void loop() {
        follower.update();
        statePathUpdate();

        telemetry.addData("Path State", pathState.toString());
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading (deg)", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Path Time", pathTimer.seconds());
        telemetry.addData("OpMode Time", opmodeTimer.seconds());
        telemetry.update();
    }

    @Override
    public void stop() {
        stopFeeding();
        setIntake(0);
        shootmotor.setPower(0);
    }
}
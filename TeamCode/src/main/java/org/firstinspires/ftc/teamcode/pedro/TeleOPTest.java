package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp
public class TeleOPTest extends OpMode {

    private DcMotor intakemotor;
    private DcMotor shootmotor;

    Follower follower;
    PoseFactory p = PoseFactory.degrees();

    Pose startPose = p.of(0, 0, 90);

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();
    }

    @Override
    public void loop() {
        ManualDrive.driveOrHold(follower,
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x
        );
        telemetry.addData("x position", follower.pose().x());
        telemetry.addData("y position", follower.pose().y());
        telemetry.update();
        follower.update();

    }

    private void leftTrigger() {
        shootmotor.setPower(-gamepad2.left_trigger * 1);

    }
}

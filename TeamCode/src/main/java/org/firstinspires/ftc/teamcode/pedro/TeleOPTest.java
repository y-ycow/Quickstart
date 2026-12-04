package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp
public class TeleOPTest extends OpMode {

    private DcMotor intakemotor;
    private DcMotor shootmotor;

    private DcMotor gateMotor;
    private Servo ShooterSpinServo;


    Follower follower;
    PoseFactory p = PoseFactory.degrees();
    boolean intakeOn;

    boolean gateOn;
    double hoodAngle;
    double ydistfromhive;
    double xdistfromhive;
    double ServoSpintoHive;

    double HoodAngleAfterRotation;



    Pose startPose = p.of(24, 0, 90);



    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();
        intakeOn = false;
        intakemotor = hardwareMap.get(DcMotor.class, "intakemotor");
        gateMotor = hardwareMap.get(DcMotor.class, "gateMotor");
        shootmotor = hardwareMap.get(DcMotor.class, "shootmotor");
        ShooterSpinServo = hardwareMap.get(Servo.class, "ShooterSpinServo");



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
        telemetry.addData("Targetangle", hoodAngle);
        telemetry.addData("Rotation", Math.toDegrees(follower.pose().heading())-90);
        telemetry.addData("HoodAngleAfterRotation (Targetangle - Rotation)", HoodAngleAfterRotation);
        telemetry.update();
        follower.update();
        leftTrigger();
        buttonA();
        buttonB();
        rightBumper();

    }

    private void leftTrigger() {
        shootmotor.setPower(-gamepad2.left_trigger * 1);

    }

    private void rightBumper() {
        xdistfromhive = 24-follower.pose().x();
        ydistfromhive = 24-follower.pose().y();
        hoodAngle = 90-(Math.toDegrees(Math.atan(ydistfromhive/xdistfromhive)));
        HoodAngleAfterRotation = hoodAngle + (Math.toDegrees(follower.pose().heading()) -90);
        ServoSpintoHive = (-(HoodAngleAfterRotation/360)+ 0.5);
        ShooterSpinServo.setPosition(ServoSpintoHive);
    }
    private void buttonA() {
        if (intakeOn == false && gamepad2.aWasPressed()) {
            intakemotor.setPower(-0.9);
            intakeOn = true;

        }
        else if (intakeOn == true && gamepad2.aWasPressed()){
            intakemotor.setPower(0);
            intakeOn = false;
        }
        

    }
    private void buttonB() {
        if (gateOn == false && gamepad2.backWasPressed()) {
            gateMotor.setPower(.9);
            gateOn = true;
        }
        else if (gateOn == true && gamepad2.aWasPressed()) {
            gateMotor.setPower(0);
            gateOn = false;


        }// testzbvnbvnb
    }

}

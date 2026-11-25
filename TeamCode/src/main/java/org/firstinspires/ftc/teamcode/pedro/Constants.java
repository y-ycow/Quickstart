package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {

public static MecanumConfig drivetrainConfig = new MecanumConfig(c ->{
    c.frontLeftName.set("FrontLeftMotor");
    c.frontRightName.set("FrontRightMotor");
    c.backLeftName.set("BackLeftMotor");
    c.backRightName.set("BackRightMotor");
    c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
    c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
    c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
    c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    c.manualBrakeMode.set(true);
});

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(3.830503628948542);
        c.yPodOffset.set(-0.5345193232138327);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.25442323494501173);
                Controller secondaryTranslationalForward = Controller.proportional(0.09400258699813777);
                Controller primaryTranslationalLateral = Controller.proportional(0.33934575076728174);
                Controller secondaryTranslationalLateral = Controller.proportional(0.12537918742305182);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01794473675692468));
                c.brake.set(Controller.proportionalFeedforward(0.015253026243385976));

                c.headingFeedback.set(Controller.proportional(4.588799281824584));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.048622599757627526, 0.005057672841111179));

                c.linearBrakeCoefficients.set(Matrix.diag(0.07374059382353584, 0.05441643907005154));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0011741188976143932, 0.0014086734834056916));

                c.maxAchievableForwardVelocity.set(58.310874338848464);
                c.maxAchievableStrafeVelocity.set(49.149396800520115);
                c.naturalForwardDeceleration.set(30.896711096797002);
                c.naturalStrafeDeceleration.set(55.71746712421902);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
}}
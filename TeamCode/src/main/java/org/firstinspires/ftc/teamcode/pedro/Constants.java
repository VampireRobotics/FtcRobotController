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

import java.util.OptionalDouble;

public class Constants {

    /** ticks/mm ale pod-urilor Pinpoint (goBILDA 4-bar standard = 19.894; calibrat = 23.5). */
    public static final double TICKS_PER_MM = 23.5;

    // ===== DRIVETRAIN =====
    // Nume motoare si directii din Sasiu.java
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftFront");
        c.backLeftName.set("leftRear");
        c.frontRightName.set("rightFront");
        c.backRightName.set("rightRear");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    // ===== LOCALIZER (PINPOINT) =====
    // TODO: masoara xPodOffset si yPodOffset in inch de la centrul robotului
    //       xPod = roata care masoara strafeul (perpendiculara pe directia inainte)
    //       yPod = roata care masoara forwardul (paralela cu directia inainte)
    //       Daca odometria merge invers, schimba FORWARD -> REVERSED pe axa respectiva
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        // Scala calibrata din teste (72 in reali => ~85 raportati, x1.18): 19.894 * 1.18 = 23.5.
        // Daca scoti linia asta, se foloseste podType (19.894 ticks/mm).
        c.ticksPerUnit.set(OptionalDouble.of(TICKS_PER_MM));
        c.encoderResolutionUnit.set(DistanceUnit.MM);
        c.xPodOffset.set(6.472);
        c.yPodOffset.set(3.307);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // ===== ALGORITHM (FORESIGHT) =====
    // Valorile de mai jos sunt placeholdere rezonabile pentru mecanum.
    // Ruleaza ForesightTuner din Tuning OpMode ca sa le calibrezi pe robotul tau.
    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        Controller primaryForward   = Controller.proportional(0.3);
        Controller secondaryForward = Controller.proportional(0.1);
        Controller primaryStrafe    = Controller.proportional(0.3);
        Controller secondaryStrafe  = Controller.proportional(0.1);

        c.forwardTranslational.set(Controller.piecewise(secondaryForward).put(2.5, primaryForward));
        c.strafeTranslational.set(Controller.piecewise(secondaryStrafe).put(2.5, primaryStrafe));

        c.coast.set(Controller.proportionalFeedforward(0.015));
        c.brake.set(Controller.proportionalFeedforward(0.03));

        c.headingFeedback.set(Controller.proportional(0.5));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.1, 0.05));

        c.linearBrakeCoefficients.set(Matrix.diag(0.05, 0.05));
        c.quadraticBrakeCoefficients.set(Matrix.diag(0.001, 0.001));

        c.maxAchievableForwardVelocity.set(60.0);
        c.maxAchievableStrafeVelocity.set(40.0);
        c.naturalForwardDeceleration.set(40.0);
        c.naturalStrafeDeceleration.set(30.0);
    });

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}

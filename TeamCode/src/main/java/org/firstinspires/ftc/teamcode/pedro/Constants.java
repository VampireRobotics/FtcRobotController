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
        c.frontRightName.set("rightFront");
        c.backLeftName.set("leftRear");
        c.backRightName.set("rightRear");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    // ===== LOCALIZER (PINPOINT) =====
//    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
//        c.name.set("pinpoint");
//        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
//        // Scala calibrata din teste (72 in reali => ~85 raportati, x1.18): 19.894 * 1.18 = 23.5.
//        // Daca scoti linia asta, se foloseste podType (19.894 ticks/mm).
//        c.ticksPerUnit.set(OptionalDouble.of(TICKS_PER_MM));
//        c.encoderResolutionUnit.set(DistanceUnit.MM);
//        c.xPodOffset.set(6.472);
//        c.yPodOffset.set(3.307);
//        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
//        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
//        c.globalDistanceUnit.set(DistanceUnit.INCH);
//        c.offsetUnits.set(DistanceUnit.INCH);
//    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.ticksPerUnit.set(OptionalDouble.of(TICKS_PER_MM));
        c.encoderResolutionUnit.set(DistanceUnit.MM);
        c.xPodOffset.set(5.353892769400529);//6.472
        c.yPodOffset.set(-2.3629268135611468);//3.307
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // ===== ALGORITHM (FORESIGHT) =====
    // Vitezele, deceleratiile, franarea si coast/brake sunt cele masurate cu ForesightTuner.
    // kP-urile sunt micsorate fata de tuner: el le calculeaza kP = (tau/K) * alpha^2, cu alpha prea mare
    // pentru intarzierile reale (bucla + Pinpoint + motoare), si robotul oscila stanga-dreapta.
    // Daca rulezi iar ForesightTuner, NU copia direct kP-urile lui: heading x0.26, translational
    // primary x0.47, secondary x0.65.
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.216); // tuner: 0.4584
                Controller secondaryTranslationalForward = Controller.proportional(0.110); // tuner: 0.1694
                Controller primaryTranslationalLateral = Controller.proportional(0.414); // tuner: 0.8783
                Controller secondaryTranslationalLateral = Controller.proportional(0.211); // tuner: 0.3245

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.00976417911224479));
                c.brake.set(Controller.proportionalFeedforward(0.00829955224540807));

                c.headingFeedback.set(Controller.proportional(2.9)); // putere/rad; tuner: 11.09
                // implicit 0.35 / 0.45; marite ca robotul sa tina pozitia la capat si cu kP-uri mai mici
                c.holdPointHeadingScaling.set(0.8);
                c.holdPointTranslationalScaling.set(0.7);
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.10454943649351546, 0.011118148073263646));

                c.linearBrakeCoefficients.set(Matrix.diag(0.17256974396984376, 0.11571640028379002));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0031340321691263845, 0.0023053147739120405));

                c.maxAchievableForwardVelocity.set(86.92559276161094);
                c.maxAchievableStrafeVelocity.set(70.74629523423688);
                c.naturalForwardDeceleration.set(28.152634156193304);
                c.naturalStrafeDeceleration.set(67.89384469333774);
            }
    );
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}

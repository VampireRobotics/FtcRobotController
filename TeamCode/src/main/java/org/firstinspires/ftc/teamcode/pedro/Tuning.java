package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

/**
 * Robot: mecanum + goBILDA Pinpoint cu 2 pod-uri de odometrie.
 * Ordinea in care se ruleaza: 1) Mecanum  2) Pinpoint  3) (copiezi valorile in Constants)
 * 4) Foresight  5) (copiezi valorile in Constants)  6) Tests.
 */
public class Tuning {

    /** 1. Gaseste directiile motoarelor mecanum. */
    @Tuner
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }

    /** 2. Directii pod-uri + offset-uri (+ scalar daca pod-ul e custom). */
    @Tuner
    public static Procedure pinpointTuner() {
        return new PinpointTuner();
    }

    /** 4. Calibreaza algoritmul Foresight (viteze, deceleratii, PID-uri translationale, heading). */
    @Tuner
    public static Procedure foresightTuner() {
        return new ForesightTuner(
                h -> new PinpointLocalizer(h, Constants.localizerConfig),
                h -> new Mecanum(h, Constants.drivetrainConfig));
    }

    /** 6. Teste: Localization, Odometry, Driving, Pose, Hold, Line, Curve, Interpolation. */
    @Tuner
    public static Procedure tests() {
        return new Tests(
                h -> new Mecanum(h, Constants.drivetrainConfig),
                h -> new PinpointLocalizer(h, Constants.localizerConfig),
                () -> new Foresight(Constants.foresightConfig));
    }
}

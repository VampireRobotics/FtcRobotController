package autotune;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import hardwareParts.IntakeBiobuzz;
import hardwareParts.ShooterPSV;
import hardwareParts.turelaodometrieNew;

/**
 * Hands-on check of the loaded gains, with live graphs in Panels (Graph tab) and FTC Dashboard:
 *   A = shooter to VERIFY_RPM, X = shooter to 0.6*VERIFY_RPM, B = shooter off
 *   dpad left / right / up = turret to +30 / -30 / 0 deg
 *   right bumper (hold) = transfer at VERIFY_TRANSFER_RPM
 */
//@Disabled
@Config
@TeleOp(name = "AutoTune Verify", group = "AutoTune")
public class AutoTuneVerify extends LinearOpMode {

    public static double VERIFY_RPM = 3500;
    public static double VERIFY_TRANSFER_RPM = 1650;

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        ShooterPSV shooter = new ShooterPSV(hardwareMap, telemetry, null);
        turelaodometrieNew turret = new turelaodometrieNew(hardwareMap);
        IntakeBiobuzz intake = new IntakeBiobuzz(hardwareMap, telemetry);
        turret.init();
        turret.enableTurelaFixa();
        turelaodometrieNew.FIXA_REL_DEG = 0;

        telemetry.addLine("Turret must point straight ahead now (becomes 0).");
        telemetry.addLine("Gains file: " + GainStore.file().getAbsolutePath());
        telemetry.update();
        waitForStart();
        turret.permiteMotor();

        boolean shooterOn = false;
        while (opModeIsActive()) {
            // on() resets the integrator, so call it only when switching on (not every loop while held)
            if (gamepad1.b) {
                shooter.off();
                shooterOn = false;
            } else if (gamepad1.a || gamepad1.x) {
                if (!shooterOn) { shooter.on(); shooterOn = true; }
                shooter.setTargetRPM(gamepad1.a ? VERIFY_RPM : 0.6 * VERIFY_RPM);
            }
            if (gamepad1.dpad_left) turelaodometrieNew.FIXA_REL_DEG = 30;
            if (gamepad1.dpad_right) turelaodometrieNew.FIXA_REL_DEG = -30;
            if (gamepad1.dpad_up) turelaodometrieNew.FIXA_REL_DEG = 0;
            if (gamepad1.right_bumper) intake.setTransferRPM(VERIFY_TRANSFER_RPM);
            else intake.stopTransfer();

            shooter.read();
            shooter.update();
            shooter.write();
            turret.loop();

            TelemetryPacket p = new TelemetryPacket();
            p.put("shooter/target", shooter.TARGET);
            p.put("shooter/rpm", shooter.wheelVelocityRPM);
            p.put("shooter/power", shooter.POWER);
            p.put("turret/target", turelaodometrieNew.FIXA_REL_DEG);
            p.put("turret/angle", turret.currentRelDeg);
            p.put("turret/power", turret.power);
            p.put("transfer/target", intake.targetTransferRPM);
            p.put("transfer/rpm", intake.getTransferRPM());
            FtcDashboard dash = FtcDashboard.getInstance();
            if (dash != null) dash.sendTelemetryPacket(p);

            // Panels Graph: one "key: value" line per value (Locale.US: dot as decimal separator)
            TelemetryManager pt = PanelsTelemetry.INSTANCE.getTelemetry();
            if (pt.getShouldUpdateLines()) {
                graph(pt, "shooter/target", shooter.TARGET);
                graph(pt, "shooter/rpm", shooter.wheelVelocityRPM);
                graph(pt, "shooter/power", shooter.POWER);
                graph(pt, "turret/target", turelaodometrieNew.FIXA_REL_DEG);
                graph(pt, "turret/angle", turret.currentRelDeg);
                graph(pt, "turret/power", turret.power);
                graph(pt, "transfer/target", intake.targetTransferRPM);
                graph(pt, "transfer/rpm", intake.getTransferRPM());
                pt.update();
            }

            telemetry.addData("Shooter kS/kV/kP/kI", "%.3f / %.3f / %.3f / %.3f",
                    ShooterPSV.kS, ShooterPSV.kV, ShooterPSV.kP, ShooterPSV.kI);
            telemetry.addData("Shooter target / rpm", "%.0f / %.0f", shooter.TARGET, shooter.wheelVelocityRPM);
            telemetry.addData("Turret kP/kD/kS/kFF", "%.4f / %.5f / %.3f / %.5f",
                    turelaodometrieNew.kP, turelaodometrieNew.kD, turelaodometrieNew.kS, turelaodometrieNew.kFF);
            telemetry.addData("Turret target / angle", "%.1f / %.1f", turelaodometrieNew.FIXA_REL_DEG, turret.currentRelDeg);
            telemetry.addData("Transfer PIDF", IntakeBiobuzz.transferPID.toString());
            telemetry.addData("Transfer rpm", "%.0f", intake.getTransferRPM());
            telemetry.update();
        }
        shooter.off();
        turret.setRawPower(0);
        intake.stopTransfer();
    }

    private static void graph(TelemetryManager pt, String key, double value) {
        pt.addData(key, String.format(java.util.Locale.US, "%.4f", value));
    }
}

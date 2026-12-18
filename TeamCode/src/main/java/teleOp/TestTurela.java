package teleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import hardwareParts.TurelaBioBuzz;

/**
 * Test turela, fara controler: motorul e liber (se misca cu mana) si primeste putere doar cat tii un trigger.
 * Porneste cu turela dreapta in fata.
 */
@TeleOp(name = "Test Turela", group = "test")
public class TestTurela extends LinearOpMode {

    @Override
    public void runOpMode() {
        TurelaBioBuzz turela = new TurelaBioBuzz(hardwareMap);
        turela.motorTurela.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        waitForStart();
        turela.init(); // pozitia de acum (drept in fata) = 0; update() nu e chemat, deci fara controler

        int ticksStart = turela.motorTurela.getCurrentPosition();
        double unghiStart = turela.readAngleDeg();

        while (opModeIsActive()) {
            double unghi = turela.readAngleDeg();

            double u = 0.25 * (gamepad1.right_trigger > 0.5 ? 1 : 0) - 0.25 * (gamepad1.left_trigger > 0.5 ? 1 : 0);
            if ((unghi > TurelaBioBuzz.MAX_DEG - 10 && u > 0) || (unghi < TurelaBioBuzz.MIN_DEG + 10 && u < 0)) u = 0;
            turela.setRawPower(u);

            telemetry.addData("Unghi turela (deg)", "%.1f", unghi);
            telemetry.addData("Miscare de la start (deg)", "%.1f", unghi - unghiStart);
            telemetry.addData("Ticks encoder motor de la start", turela.motorTurela.getCurrentPosition() - ticksStart);
            telemetry.addData("Putere (R2 = +, L2 = -)", "%.2f", u);
            telemetry.addData("Tensiune encoder", "%.3f", turela.getEncoderVoltage());
            telemetry.addData("Rotatii HBE", turela.rotatii);
            telemetry.addData("Citiri ignorate (glitch)", turela.glitchCount);
            telemetry.update();
        }
        turela.setRawPower(0);
    }
}

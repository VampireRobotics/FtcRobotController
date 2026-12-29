package teleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
@TeleOp(name="TestShootere")
public class TestShootere extends LinearOpMode{
    @Override
    public void runOpMode() {
        DcMotorEx shooter1 = hardwareMap.get(DcMotorEx.class, "motorShooter");
        DcMotorEx shooter2 = hardwareMap.get(DcMotorEx.class, "motorShooter2");

        shooter1.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter2.setDirection(DcMotorSimple.Direction.REVERSE);

        shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        shooter1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        waitForStart();

        while (opModeIsActive()) {
            // trigger dreapta, limitat la 30% pentru test
            double putere = gamepad1.right_trigger * 0.5;

            shooter1.setPower(putere);
            shooter2.setPower(putere);

            telemetry.addData("Putere", "%.2f", putere);
            telemetry.addData("Velocity M1 / M2", "%.0f / %.0f", shooter1.getVelocity(), shooter2.getVelocity());
            telemetry.update();
        }
    }

}

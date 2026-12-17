package teleOp;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import hardwareParts.IntakeBiobuzz;

@TeleOp(name = "testIntake")
@Disabled
public class testIntake extends LinearOpMode {

    public IntakeBiobuzz intake;

    @Override
    public void runOpMode() {
        
        // Initialize the hardware using the hardwareMap from LinearOpMode
        intake = new IntakeBiobuzz(hardwareMap, telemetry);

        // Wait for the start button to be pressed on the Driver Station
        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.right_bumper) {
                intake.setTransferRPM(2200);
            } else {
                intake.setTransferRPM(0);
            }
        }
    }
}
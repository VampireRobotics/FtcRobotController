package teleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import hardwareParts.IntakeBiobuzz;

@TeleOp(name = "testIntakeSpike")
public class testIntakeSpike extends LinearOpMode {

    public IntakeBiobuzz intake;

    @Override
    public void runOpMode() {
        
        // Initialize the hardware using the hardwareMap from LinearOpMode
        intake = new IntakeBiobuzz(hardwareMap, telemetry);

        // Wait for the start button to be pressed on the Driver Station
        waitForStart();

        while (opModeIsActive()) {
            // Update the intake logic to automatically detect and shoot at 4 balls
            intake.manageIntakeAndShooting();

            // Manual intake control via right bumper
            if (gamepad1.right_bumper) {
                intake.intakeupdate();
                intake.setTransferRPM(4000);
            } else {
                intake.stop();
                intake.setTransferRPM(0);
            }

            // Display the current ball count on the driver station
            telemetry.addData("Balls Intaked", intake.intakenBallsCount);
            telemetry.update();
        }
    }
}
package autotune;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Wheel velocity PIDF for the drivetrain. Robot on blocks! Then enable it with Sasiu.VELOCITY_MODE = true. */
//@Disabled
@TeleOp(name = "AutoTune Drive Velocity", group = "AutoTune")
public class AutoTuneDriveVel extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        TuneRunner.run(this, new DriveVelocityTune());
    }
}

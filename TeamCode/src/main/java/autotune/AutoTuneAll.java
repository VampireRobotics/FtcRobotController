package autotune;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Calibrates everything in one go: intake, transfer, shooter, turret, drivetrain (DriveTune: kS / balance / heading,
 * on the floor). DriveVelocityTune is NOT here: the drive motor encoder ports carry the odometry pods.
 * Each mechanism is saved as soon as it passes, so one failure does not lose the others.
 */
//@Disabled
@TeleOp(name = "AutoTune ALL", group = "AutoTune")
public class AutoTuneAll extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        TuneRunner.run(this, new IntakeTune(), new TransferTune(), new ShooterTune(), new TurretTune(), new DriveTune());
    }
}

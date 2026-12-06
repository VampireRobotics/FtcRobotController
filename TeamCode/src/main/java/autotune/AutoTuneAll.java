package autotune;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Calibrates everything in one go: transfer, shooter, turret, drivetrain.
 * Each mechanism is saved as soon as it passes, so one failure does not lose the others.
 */
@TeleOp(name = "AutoTune ALL", group = "AutoTune")
public class AutoTuneAll extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        TuneRunner.run(this, new IntakeTune(), new TransferTune(), new ShooterTune(), new TurretTune(), new DriveVelocityTune());
    }
}

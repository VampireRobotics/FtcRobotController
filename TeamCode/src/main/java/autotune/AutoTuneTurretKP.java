package autotune;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Auto-tune doar pentru kP al turelei; celelalte gain-uri raman cum sunt. Salveaza doar daca trece. */
@TeleOp(name = "AutoTune Turret kP", group = "AutoTune")
public class AutoTuneTurretKP extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        TuneRunner.run(this, new TurretTune(TurretTune.Mode.KP));
    }
}

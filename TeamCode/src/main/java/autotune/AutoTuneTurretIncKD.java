package autotune;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** turelaIncremental: doar kD; celelalte gain-uri raman cum sunt. Salveaza doar daca trece. */
@TeleOp(name = "AutoTune Turret Inc kD", group = "AutoTune")
public class AutoTuneTurretIncKD extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        TuneRunner.run(this, new TurretTuneIncremental(TurretTuneIncremental.Mode.KD));
    }
}

package autotune;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** turelaIncremental: doar kFF (tinta in miscare); celelalte raman cum sunt. Salveaza doar daca trece. */
@TeleOp(name = "AutoTune Turret Inc kFF", group = "AutoTune")
public class AutoTuneTurretIncKFF extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        TuneRunner.run(this, new TurretTuneIncremental(TurretTuneIncremental.Mode.KFF));
    }
}

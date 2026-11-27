package hardwareParts;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * AndyMark HexBore Absolute Encoder (am-5200) pe iesirea analogica, raport 1:1.
 * Iesirea merge de la 0 la aproximativ 1 V; factorul de scalare AndyMark pana la 3.3 V
 * este 3.125, deci o rotatie completa (360 grade) inseamna 3.3 / 3.125 = 1.056 V.
 */
public class absoluteEncoder {

    private static final double SCALE_TO_3V3 = 3.125;
    private static final double REF_VOLTAGE = 3.3;

    private final AnalogInput encoder;
    public double voltage;
    public double angle;

    public absoluteEncoder(HardwareMap hardwareMap) {
        encoder = hardwareMap.get(AnalogInput.class, "encoder");
    }

    public void update() {
        voltage = encoder.getVoltage();
        angle = voltage * SCALE_TO_3V3 / REF_VOLTAGE * 360.0;
    }

    public double getVoltage() { return voltage; }
    public double getAngle()   { return (int)angle; }
}
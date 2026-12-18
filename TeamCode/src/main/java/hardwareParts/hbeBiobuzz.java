package hardwareParts;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import autotune.GainStore;

/**
 * AndyMark HexBore Absolute Encoder (am-5200), varianta FTC (fara CAN).
 *
 * Ce stim din documentatia AndyMark (docs.andymark.com, ftc-sensors/hexbore-absolute-encoder-am-5200):
 *   - senzor magnetic, absolut pe O rotatie a axului lui (0..360), zero-ul din fabrica = in dreptul crestaturii hex;
 *   - iesire ABSOLUTA analogica: 0 -> ~1 V; "scale factor to 3.3 V" = 3.125, deci capatul de scala
 *     (360 grade) = 3.3 / 3.125 = 1.056 V = 1056 mV. Unghi = mV / 1056 * 360;
 *   - iesire absoluta PWM: 12 biti (4096 pozitii / rotatie) - nu o folosim (Control Hub nu citeste PWM);
 *   - iesire CUADRATURA: 1024 pulsuri / rotatie = 4096 counts / rotatie cu decodare x4 (portul de encoder al hub-ului);
 *   - alimentare 3.3-16 V, logica 3.3 V (tolerant 5 V), conector JST-PA 4 pini, max 28 000 RPM.
 *
 * Analogul de pe Control Hub are ~1 mV rezolutie (ADC pe 0..3.3 V), deci pe 0..1.056 V avem ~1000 de trepte:
 * ~0.35 grade de HBE / mV. Zgomotul real masurat pe robot e de 2-3 grade de HBE. La trecerea prin 0 (1.056 V -> 0 V)
 * semnalul poate da 1-2 citiri intermediare (ex. 0.80 V) - cine numara rotatii trebuie sa le filtreze.
 *
 * Doua unghiuri:
 *   - rawDeg   = unghiul fata de zero-ul DIN FABRICA (0..360), direct din tensiune;
 *   - deg      = unghiul fata de zero-ul NOSTRU (-180..180) = rawDeg - ZERO_OFFSET_DEG.
 * ZERO_OFFSET_DEG = unghiul din fabrica la care turela e exact la 0 (drept in fata). Se masoara cu OpMode-ul
 * "Calibrare Zero HBE" (CalibrareZeroHBE), care il salveaza in biobuzz_gains.json (sectiunea "hbeZero") si
 * afiseaza valoarea de pus aici. Daca fisierul exista, are prioritate fata de valoarea din cod.
 *
 * Raportul HBE / turela e TurelaBioBuzz.HBE_RAPORT. Pe robotul nostru HBE e FIX pe axul motorului (175/30 = 5.83
 * rotatii de HBE la o rotatie de turela, confirmat 2026-12-17), deci 0-ul se repeta la fiecare ~61.7 grade de
 * turela: offset-ul gaseste 0-ul exact doar daca turela e pusa la init la < ~30 de grade de fata.
 * Cu HBE 1:1 pe axul turelei (HBE_RAPORT = 1) ar merge din orice pozitie.
 */
@Config
@Configurable
public class hbeBiobuzz {

    // ================= SPECIFICATII AndyMark =================
    /** "Absolute Analog Scale Factor to 3.3V" din specificatii. */
    public static double ANALOG_SCALE_TO_3V3 = 3.125;
    /** Tensiunea la care se refera factorul de scala (V). */
    public static double REF_VOLTAGE = 3.3;
    /** Counts pe rotatie in cuadratura (1024 pulsuri x 4). */
    public static final double QUAD_CPR = 4096.0;

    // ================= ZERO-UL NOSTRU =================
    /**
     * Unghiul din fabrica (0..360 grade de HBE) la care turela e la 0 adevarat. Se pune din "Calibrare Zero HBE".
     * Folosit doar daca ZERO_CALIBRATED = true (sau daca e salvat in biobuzz_gains.json).
     */
    public static double ZERO_OFFSET_DEG = 283.71; // calibrat 2026-12-17 cu CalibrareZeroHBE (= 832.2 mV)
    public static boolean ZERO_CALIBRATED = true;

    public static final String ANALOG_NAME = "absolutehbe";

    // ================= HARDWARE =================
    private final AnalogInput analog;
    private final DcMotor quad; // optional: portul de encoder in care e cablul de cuadratura (null = nefolosit)

    // ================= ULTIMA CITIRE =================
    public double voltage;
    public double mv;
    public double rawDeg;   // fata de zero-ul din fabrica, 0..360
    public double deg;      // fata de zero-ul nostru, -180..180

    /** Doar iesirea analogica, pe portul "absolutehbe". */
    public hbeBiobuzz(HardwareMap hw) {
        this(hw, ANALOG_NAME, null);
    }

    /**
     * @param analogName numele portului analog din configuratie
     * @param quadMotorName numele motorului in al carui port de encoder e cuadratura HBE, sau null
     */
    public hbeBiobuzz(HardwareMap hw, String analogName, String quadMotorName) {
        analog = hw.get(AnalogInput.class, analogName);
        quad = (quadMotorName == null) ? null : hw.get(DcMotor.class, quadMotorName);
        loadSavedZero();
    }

    // ================= CONVERSII (statice) =================

    /** Tensiunea de capat de scala (360 grade), in mV: 3300 / 3.125 = 1056 mV. */
    public static double fullScaleMv() {
        return REF_VOLTAGE * 1000.0 / ANALOG_SCALE_TO_3V3;
    }

    /** mV -> grade de HBE fata de zero-ul din fabrica (0..360). */
    public static double mvToDeg(double millivolts) {
        return wrap360(millivolts / fullScaleMv() * 360.0);
    }

    /** Grade de HBE (orice valoare, se aduce in 0..360) -> mV pe iesirea analogica. */
    public static double degToMv(double degrees) {
        return wrap360(degrees) / 360.0 * fullScaleMv();
    }

    public static double voltsToDeg(double volts) { return mvToDeg(volts * 1000.0); }
    public static double degToVolts(double degrees) { return degToMv(degrees) / 1000.0; }

    /** Offset-ul zero-ului nostru fata de cel din fabrica, in mV. */
    public static double zeroOffsetMv() { return degToMv(ZERO_OFFSET_DEG); }

    /** Counts de cuadratura -> grade de HBE (nesaturat, poate trece de 360). */
    public static double ticksToDeg(double ticks) { return ticks * 360.0 / QUAD_CPR; }
    public static double degToTicks(double degrees) { return degrees * QUAD_CPR / 360.0; }

    // ================= CITIRE =================

    /** O citire analogica; actualizeaza voltage / mv / rawDeg / deg. */
    public void update() {
        voltage = analog.getVoltage();
        mv = voltage * 1000.0;
        rawDeg = mvToDeg(mv);
        deg = toOurDeg(rawDeg);
    }

    public double getVoltage() { return voltage; }
    public double getMv()      { return mv; }
    /** Unghi fata de zero-ul din fabrica (0..360). */
    public double getRawDeg()  { return rawDeg; }
    /** Unghi fata de zero-ul nostru (-180..180); daca nu e calibrat, fata de cel din fabrica. */
    public double getDeg()     { return deg; }

    /** Unghi din fabrica -> unghi fata de zero-ul nostru (-180..180). */
    public static double toOurDeg(double factoryDeg) {
        return wrap180(factoryDeg - (isCalibrated() ? ZERO_OFFSET_DEG : 0.0));
    }

    /** Unghi fata de zero-ul nostru -> unghi din fabrica (0..360). */
    public static double toFactoryDeg(double ourDeg) {
        return wrap360(ourDeg + (isCalibrated() ? ZERO_OFFSET_DEG : 0.0));
    }

    public static boolean isCalibrated() { return ZERO_CALIBRATED; }

    /**
     * Media a n citiri analogice, ca medie CIRCULARA (merge si langa 0/360, unde media simpla ar da ~180).
     * Blocant (n citiri ale ADC-ului, ~1-2 ms fiecare): de folosit la init / calibrare, nu in loop.
     * Actualizeaza si campurile ultimei citiri cu media.
     */
    public double readAveragedRawDeg(int n) {
        double s = 0, c = 0;
        n = Math.max(1, n);
        for (int i = 0; i < n; i++) {
            double a = Math.toRadians(mvToDeg(analog.getVoltage() * 1000.0));
            s += Math.sin(a);
            c += Math.cos(a);
        }
        rawDeg = wrap360(Math.toDegrees(Math.atan2(s, c)));
        mv = degToMv(rawDeg);
        voltage = mv / 1000.0;
        deg = toOurDeg(rawDeg);
        return rawDeg;
    }

    // ================= CUADRATURA (optional) =================

    public boolean hasQuad() { return quad != null; }

    /** Counts de cuadratura (nu se reseteaza intre OpMode-uri). 0 daca nu e configurata. */
    public int getQuadTicks() { return quad == null ? 0 : quad.getCurrentPosition(); }

    /** Grade de HBE din cuadratura, cu rotatiile incluse (originea e arbitrara: unde era la pornirea hub-ului). */
    public double getQuadDeg() { return ticksToDeg(getQuadTicks()); }

    // ================= ZERO SALVAT =================

    /** Incarca offset-ul salvat de "Calibrare Zero HBE" din biobuzz_gains.json, daca exista (are prioritate). */
    public static void loadSavedZero() {
        GainStore.applyHbeZero();
    }

    /** Seteaza si salveaza pe hub offset-ul (grade din fabrica la care turela e la 0). false = nu s-a putut scrie. */
    public static boolean setAndSaveZero(double factoryDegAtTurretZero) {
        ZERO_OFFSET_DEG = wrap360(factoryDegAtTurretZero);
        ZERO_CALIBRATED = true;
        return GainStore.saveHbeZero(ZERO_OFFSET_DEG);
    }

    // ================= UTILE =================

    public static double wrap360(double d) {
        d %= 360.0;
        if (d < 0) d += 360.0;
        return d;
    }

    public static double wrap180(double d) {
        d = wrap360(d);
        if (d > 180.0) d -= 360.0;
        return d;
    }
}

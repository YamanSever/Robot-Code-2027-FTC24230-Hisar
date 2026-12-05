package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.controller.PIDController;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.lib.Debouncer;
import org.firstinspires.ftc.teamcode.lib.Util;
import org.firstinspires.ftc.teamcode.lib.math.InterpolatingDouble;
import org.firstinspires.ftc.teamcode.subsystems.feeder.Feeder;
import org.firstinspires.ftc.teamcode.subsystems.flywheel.Constant;
import org.firstinspires.ftc.teamcode.subsystems.flywheel.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.gate.Gate;
import org.firstinspires.ftc.teamcode.subsystems.light.Light;
import org.firstinspires.ftc.teamcode.subsystems.vision.Vision;

@Configurable
public class Superstructure {
    public static final Flywheel flywheel = new Flywheel();
    public static final Gate gate = new Gate();
    public static final Feeder feeder = new Feeder();
    public static final Intake intake = new Intake();
    public static final Light light = new Light();
    public static final Vision vision = new Vision();
    public static double RPM = 1700.0;
    private static boolean isShooting = false;
    public static boolean flywheelIdleMode = true;
    public static double flywheelIdleRPM = 1700.0;
    public static double aimTurn = 0.0;
    public static boolean aiming = false;
    private static boolean isIntaking = false;
    public static double AIM_KP = 0.02;
    public static double AIM_KS = 0.05;
    public static double AIM_MAX_TURN = 0.5;
    public static double AIM_STOP_TOL_DEG = 2.5;
    public static Debouncer readyDebouncer = new Debouncer(0.2);
    public static boolean manualMode = false;
    private static boolean isReversing = false;
    public static PIDController visionpid = new PIDController(AIM_KP, 0, 0);
    // Atış sırası (R1):
    //  1) Feeder PRE_REVERSE_SEC kadar geri döner (top flywheel'den ayrılır), kapı kapalı.
    //  2) Flywheel hıza ulaşıp hedefe kilitlenince feeder kapı kapalıyken PRESS_SEC çalışır
    //     (toplar kapıya yaslanır).
    //  3) Sonra kapı açılır; flywheel hazır oldukça feeder + intake besler.
    public static double PRE_REVERSE_SEC = 0.0;     // 0 = geri çekme kapalı (açmak için örn. 0.2)
    public static double PRE_REVERSE_POWER = -0.4;
    public static double PRESS_SEC = 0.3;
    public static double PRESS_FEEDER_POWER = 0.7;
    public static double FEED_FEEDER_POWER = 0.7;
    public static double FEED_INTAKE_POWER = 0.55;
    private static final ElapsedTime shootTimer = new ElapsedTime();
    private static final ElapsedTime pressTimer = new ElapsedTime();
    private static boolean pressStarted = false;
    private static boolean gateReleased = false;

    public static void init(HardwareMap hardwareMap) {
        flywheel.init(hardwareMap);
        gate.init(hardwareMap);
        feeder.init(hardwareMap);
        intake.init(hardwareMap);
        light.init(hardwareMap);
        vision.init(hardwareMap);
    }

    public static void periodic() {

        if (flywheelIdleMode && !isShooting) {
            flywheel.setSetpointRPM(flywheelIdleRPM);
        }

        flywheel.periodic();
        gate.periodic();
        feeder.periodic();
        intake.periodic();
        light.periodic();
        vision.periodic();
    }

    public static void read() {
        flywheel.read();
        gate.read();
        feeder.read();
        intake.read();
        light.read();
        vision.read();
    }

    public static void write() {
        flywheel.write();
        gate.write();
        feeder.write();
        intake.write();
        light.write();
        vision.write();
    }

    public static void reset() {
        flywheel.reset();
        gate.reset();
        feeder.reset();
        intake.reset();
        light.reset();
        vision.reset();
        flywheelIdleMode = true;
        isShooting = false;
        isReversing = false;
        isIntaking = false;
        aiming = false;
        aimTurn = 0.0;
        pressStarted = false;
        gateReleased = false;
        readyDebouncer.reset();
    }

    public static void setShootSystem(){
        if (!isShooting) {
            shootTimer.reset(); // tuşa ilk basıldığı an: geri çekme başlar
            pressStarted = false;
            gateReleased = false;
        }
        isShooting = true;

        if(!manualMode){
            flywheel.setSetpointRPM(Constant.ShootingParams.kRPMMap.getInterpolated(new InterpolatingDouble(Superstructure.vision.ty)).value);
        }else {
            flywheel.setSetpointRPM(RPM);
        }

        aiming = vision.tv;
        aimTurn = getAimTurn();

        boolean lockOk = manualMode || isLocked();

        boolean ready = flywheel.IsAtSetpoint() && lockOk;

        if (shootTimer.seconds() < PRE_REVERSE_SEC) {
            // 1) Kısa geri çekme, kapı kapalı
            gate.close();
            feeder.setFeederMotor(PRE_REVERSE_POWER);
            intake.setIntakeMotor(0.0);
        } else if (!gateReleased) {
            // 2) Flywheel hazır olunca feeder kapı kapalıyken PRESS_SEC çalışır
            gate.close();
            if (!pressStarted && ready) {
                pressStarted = true;
                pressTimer.reset();
            }
            if (pressStarted) {
                feeder.setFeederMotor(PRESS_FEEDER_POWER);
                intake.setIntakeMotor(0.0);
                if (pressTimer.seconds() >= PRESS_SEC) {
                    gateReleased = true;
                }
            } else {
                feeder.setFeederMotor(0.0);
                intake.setIntakeMotor(0.0);
            }
        }

        if (gateReleased) {
            // 3) Kapı açık; flywheel hazır oldukça besle
            gate.open();
            if (ready) {
                feeder.setFeederMotor(FEED_FEEDER_POWER);
                intake.setIntakeMotor(FEED_INTAKE_POWER);
            } else {
                feeder.setFeederMotor(0.0);
                intake.setIntakeMotor(0.0);
            }
        }

        isIntaking = false;
        isReversing = false;
    }

    public static double getAimTurn() {
        if (!vision.tv) {
            visionpid.reset();
            return 0.0;
        }
        if (Util.epsilonEquals(vision.tx, 0.0, AIM_STOP_TOL_DEG)) {
            return 0.0;
        }
        visionpid.setPID(AIM_KP, 0, 0);
        double turn = visionpid.calculate(vision.tx, 0.0);   // = -kP * tx
        turn += -AIM_KS * Math.signum(vision.tx);
        return Math.max(-AIM_MAX_TURN, Math.min(AIM_MAX_TURN, turn));
    }

    public static boolean isLocked() {
        return readyDebouncer.calculate(vision.tv && Util.epsilonEquals(vision.tx, 0.0, AIM_STOP_TOL_DEG));
    }

    public static void startIntake(){
        isIntaking = true;
        aiming = false;
        isReversing = false;
        aimTurn = 0.0;
        intake.setIntakeMotor(0.9);
        feeder.setFeederMotor(0.9);
    }

    public static void reverseIntake(){
        isReversing = true;
        isIntaking = false;
        aiming = false;
        aimTurn = 0.0;
        intake.setIntakeMotor(-0.9);
        feeder.setFeederMotor(-0.9);
    }

    public static void stopSystem(){
        gate.close();
        pressStarted = false;
        gateReleased = false;
        isReversing = false;
        isShooting = false;
        feeder.setFeederMotor(0.0);
        intake.setIntakeMotor(0.0);
        isIntaking = false;
        aiming = false;
        aimTurn = 0.0;
    }

    public static void updateLight() {
        boolean locked = isLocked();

        if (isReversing) {
            light.setColor(Light.Color.ORANGE);
        } else if (isShooting && locked && flywheel.IsAtSetpoint() && gate.isOpen()) {
            light.setColor(Light.Color.GREEN);
        } else if (isShooting && locked) {
            light.blink(Light.Color.GREEN, 4);
        } else if (isShooting) {
            light.setColor(Light.Color.BLUE);
        } else if (isIntaking) {
            light.setColor(Light.Color.VIOLET);
        } else {
            light.setColor(Light.Color.YELLOW);
        }
    }

    public static void initLight(Light.Color allianceColor) {
        light.setColor(allianceColor);
        light.write();
    }

}
package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.lib.Util;
import org.firstinspires.ftc.teamcode.subsystems.feeder.Feeder;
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
    public static double RPM = 1900.0;
    private static boolean isShooting = false;
    public static boolean flywheelIdleMode = true;
    public static double flywheelIdleRPM = 1500.0;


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
    }

    public static void setShootSystem(){
        isShooting = true;
        gate.open();
        flywheel.setSetpointRPM(RPM);
        if(flywheel.IsAtSetpoint()){
            if(gate.isOpen()){
                feeder.setFeederMotor(0.8);
                intake.setIntakeMotor(0.8);
            }
        }
        isIntaking = false;
    }

    public static void startIntake(){
        isIntaking = true;
        intake.setIntakeMotor(0.9);
        feeder.setFeederMotor(0.9);
    }

    public static void stopSystem(){
        gate.close();
        isShooting = false;
        feeder.setFeederMotor(0.0);
        intake.setIntakeMotor(0.0);
        isIntaking = false;
    }

    private static boolean isIntaking = false;
    public static double LOCK_TOLERANCE_DEG = 2.5;

    public static void updateLight() {
        boolean locked = vision.tv && Util.epsilonEquals(vision.tx, 0.0, LOCK_TOLERANCE_DEG);

        if (isShooting && locked && flywheel.IsAtSetpoint() && gate.isOpen()) {
            light.setColor(Light.Color.GREEN);          // her şey hazır
        } else if (isShooting && locked) {
            light.blink(Light.Color.GREEN, 4);          // hedefe kilitlendi
        } else if (isShooting) {
            light.setColor(Light.Color.BLUE);           // hedef arıyor
        } else if (isIntaking) {
            light.setColor(Light.Color.VIOLET);         // intake
        } else {
            light.setColor(Light.Color.YELLOW);         // genel mod
        }
    }

    /** Init aşamasında (Start'tan önce) çağrılır. */
    public static void initLight() {
        light.setColor(Light.Color.RED);
        light.write();
    }
}
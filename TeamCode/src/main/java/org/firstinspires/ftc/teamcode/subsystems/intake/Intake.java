package org.firstinspires.ftc.teamcode.subsystems.intake;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.wrappers.WSubsystem;

public class Intake extends WSubsystem {
    DcMotorEx intakeMotor;

    ServoImplEx intakeLServo;
    ServoImplEx intakeRServo;

    private static final double TOTAL_RANGE_DEG = 300.0;
    public static double ARM_UP_DEG   = 76.0;
    public static double ARM_DOWN_DEG = 214.0;
    private double armTargetDeg = ARM_UP_DEG;

    @Override
    public void init(HardwareMap hardwareMap) {
        intakeMotor = hardwareMap.get(DcMotorEx.class,"intakeMotor");
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        intakeLServo = hardwareMap.get(ServoImplEx.class, "intakeLServo");
        intakeRServo = hardwareMap.get(ServoImplEx.class, "intakeRServo");

        intakeLServo.setPwmRange(new PwmControl.PwmRange(500, 2500));
        intakeRServo.setPwmRange(new PwmControl.PwmRange(500, 2500));

        intakeLServo.setDirection(Servo.Direction.REVERSE);
        intakeRServo.setDirection(Servo.Direction.FORWARD);
    }

    public void setIntakeMotor(double speed){
        intakeMotor.setPower(speed);
    }

    public void armUp()   { setArmAngle(ARM_UP_DEG); }
    public void armDown() { setArmAngle(ARM_DOWN_DEG); }

    public void setArmAngle(double deg) {
        armTargetDeg = Math.max(0.0, Math.min(TOTAL_RANGE_DEG, deg));
    }

    private static double degToPos(double deg) {
        return deg / TOTAL_RANGE_DEG;
    }

    @Override
    public void periodic() { }

    @Override
    public void read() { }

    @Override
    public void write() {
        double pos = degToPos(armTargetDeg);
        intakeLServo.setPosition(pos);
        intakeRServo.setPosition(pos);
    }

    @Override
    public void reset() {
        armTargetDeg = ARM_UP_DEG;
    }
}

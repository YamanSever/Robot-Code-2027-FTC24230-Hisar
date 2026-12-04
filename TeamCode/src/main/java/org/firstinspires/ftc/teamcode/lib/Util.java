package org.firstinspires.ftc.teamcode.lib;

public class Util {
    private Util() {}

    public static boolean epsilonEquals(double a, double b, double epsilon) {
        return (a - epsilon <= b) && (a + epsilon >= b);
    }
}
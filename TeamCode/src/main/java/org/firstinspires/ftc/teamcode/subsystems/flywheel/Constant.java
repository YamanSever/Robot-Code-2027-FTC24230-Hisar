package org.firstinspires.ftc.teamcode.subsystems.flywheel;

import org.firstinspires.ftc.teamcode.lib.math.InterpolatingDouble;
import org.firstinspires.ftc.teamcode.lib.math.InterpolatingTreeMap;

public class Constant   {
    public static class ShootingParams {
        public static double[][] kRPMValues = {
                {7.6, 1680},
                {-0.9, 1680},
                {-4.5, 1780}
        };

        public static InterpolatingTreeMap<InterpolatingDouble, InterpolatingDouble> kRPMMap = new InterpolatingTreeMap<>();

        static {
            for (double[] pair : kRPMValues) {
                kRPMMap.put(new InterpolatingDouble(pair[0]), new InterpolatingDouble(pair[1]));
            }
         }
    }
}

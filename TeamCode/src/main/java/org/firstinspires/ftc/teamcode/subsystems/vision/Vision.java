    package org.firstinspires.ftc.teamcode.subsystems.vision;

    import com.qualcomm.hardware.limelightvision.LLResult;
    import com.qualcomm.hardware.limelightvision.Limelight3A;
    import com.qualcomm.robotcore.hardware.HardwareMap;
    import org.firstinspires.ftc.teamcode.wrappers.WSubsystem;

    public class Vision extends WSubsystem {
        public static double MAX_STALENESS_MS = 100;
        public Limelight3A LL3;
        private int pipeline = 0;
        public boolean tv = false;
        public double tx = 0.0;
        public double ty = 0.0;

        @Override
        public void init(HardwareMap hardwareMap) {
            LL3 = hardwareMap.get(Limelight3A.class, "limelight");
            LL3.setPollRateHz(100);
            LL3.start();
        }

        public void setPipeline(int pipeline) {
            this.pipeline = pipeline;
            LL3.pipelineSwitch(pipeline);
            clear();
        }

        @Override
        public void read() {
            LLResult r = LL3.getLatestResult();
            if (r == null || !r.isValid()
                    || r.getStaleness() > MAX_STALENESS_MS
                    || r.getPipelineIndex() != pipeline) {
                clear();
                return;
            }
            tv = true;
            tx = r.getTx();
            ty = r.getTy();
        }

        private void clear() { tv = false; tx = 0.0; ty = 0.0; }
        public void stop() { LL3.stop(); }
        @Override
        public void periodic() {}
        @Override
        public void write() {}
        @Override
        public void reset() {clear();}
    }
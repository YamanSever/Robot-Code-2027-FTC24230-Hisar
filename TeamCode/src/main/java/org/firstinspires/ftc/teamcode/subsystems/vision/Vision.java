    package org.firstinspires.ftc.teamcode.subsystems.vision;

    import com.qualcomm.hardware.limelightvision.LLResult;
    import com.qualcomm.hardware.limelightvision.LLResultTypes;
    import com.qualcomm.hardware.limelightvision.Limelight3A;
    import com.qualcomm.robotcore.hardware.HardwareMap;
    import org.firstinspires.ftc.teamcode.wrappers.WSubsystem;

    import java.util.Collections;
    import java.util.HashSet;
    import java.util.List;
    import java.util.Set;

    public class Vision extends WSubsystem {
        public static double MAX_STALENESS_MS = 100;
        public Limelight3A LL3;
        private int pipeline = 0;
        public boolean tv = false;
        public double tx = 0.0;
        public double ty = 0.0;

        /** Bu döngüde görülen AprilTag ID'leri (read() içinde güncellenir). */
        private final Set<Integer> visibleTagIds = new HashSet<>();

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

            // Görülen AprilTag ID'lerini topla (yalnızca AprilTag/Fiducial pipeline'ında dolar)
            visibleTagIds.clear();
            List<LLResultTypes.FiducialResult> tags = r.getFiducialResults();
            if (tags != null) {
                for (LLResultTypes.FiducialResult tag : tags) {
                    visibleTagIds.add(tag.getFiducialId());
                }
            }
        }

        /**
         * Verilen ID'lerden en az biri görülüyor mu?
         * Örnek: vision.seesTag(20)  veya  vision.seesTag(21, 22, 23)
         */
        public boolean seesTag(int... ids) {
            for (int id : ids) {
                if (visibleTagIds.contains(id)) return true;
            }
            return false;
        }

        /** Verilen ID'lerin hepsi aynı anda görülüyor mu? */
        public boolean seesAllTags(int... ids) {
            for (int id : ids) {
                if (!visibleTagIds.contains(id)) return false;
            }
            return ids.length > 0;
        }

        /** Şu an görülen tüm ID'ler (telemetri için). */
        public Set<Integer> getVisibleTagIds() {
            return Collections.unmodifiableSet(visibleTagIds);
        }

        private void clear() { tv = false; tx = 0.0; ty = 0.0; visibleTagIds.clear(); }
        public void stop() { LL3.stop(); }
        @Override
        public void periodic() {}
        @Override
        public void write() {}
        @Override
        public void reset() {clear();}
    }

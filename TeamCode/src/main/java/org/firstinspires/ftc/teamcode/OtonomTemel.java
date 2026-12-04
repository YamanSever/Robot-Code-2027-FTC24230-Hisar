package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Superstructure;
import org.firstinspires.ftc.teamcode.subsystems.drive.Constants;
import org.firstinspires.ftc.teamcode.subsystems.light.Light;

/**
 * ÖĞRENCİLER İÇİN OTONOM TEMEL SINIFI
 *
 * Yeni bir otonom yazmak için:
 *   1) Bu sınıftan türeyen bir sınıf oluştur (extends OtonomTemel).
 *   2) baslangicPozu() ve kirmiziIttifak() metotlarını doldur.
 *   3) otonom() metodunun içine adımları sırayla yaz:
 *
 *        ileriGit(24);
 *        atisYap();
 *        kolIndir();
 *        toplayarakIleriGit(20);
 *        kolKaldir();
 *
 * Her fonksiyon işi BİTENE kadar bekler, sonra bir sonraki satıra geçilir.
 * Birimler: mesafe = inç, açı = derece, süre = saniye.
 */
public abstract class OtonomTemel extends LinearOpMode {

    // ---------------- Ayarlar (robotta test ederek değiştirin) ----------------
    /** Bir sürüş hareketi en fazla bu kadar sürebilir; sonra vazgeçilir. */
    public static double SURUS_ZAMAN_ASIMI_SN = 4.0;
    /** Dönüşte bu kadar dereceye yaklaşınca "tamam" sayılır. */
    public static double DONUS_TOLERANS_DERECE = 3.0;
    public static double DONUS_ZAMAN_ASIMI_SN = 2.0;
    /** Besleme başladıktan sonra kaç saniye top atılsın. */
    public static double ATIS_SURESI_SN = 3.0;
    /** Limelight hedefe kilitlenemezse bu kadar saniye sonra kilitsiz atış yapılır. */
    public static double KILITSIZ_ATIS_SN = 3.0;
    /** Atış en fazla bu kadar sürebilir (hiç atış olmasa bile). */
    public static double ATIS_ZAMAN_ASIMI_SN = 7.0;
    /** Intake kolunun inip kalkması için beklenen süre. */
    public static double KOL_HAREKET_SURESI_SN = 0.4;

    /** Otonom bittiğinde robotun son konumu (TeleOp başlangıcında kullanılabilir). */
    public static Pose sonPoz = new Pose(0, 0, 0);

    protected Follower follower;

    // ---------------- Öğrencilerin dolduracağı kısımlar ----------------

    /** Robotun sahadaki başlangıç konumu. Örnek: poz(56, 7, 90) */
    protected abstract Pose baslangicPozu();

    /** Kırmızı ittifak ise true, mavi ise false. */
    protected abstract boolean kirmiziIttifak();

    /** Otonom adımları buraya sırayla yazılır. */
    protected abstract void otonom();

    // ---------------- Çalıştırma (dokunmaya gerek yok) ----------------

    @Override
    public final void runOpMode() {
        follower = Constants.create(hardwareMap);
        follower.setPose(baslangicPozu());
        follower.update();

        Superstructure.init(hardwareMap);
        Superstructure.vision.setPipeline(kirmiziIttifak() ? 0 : 1);
        Superstructure.reset();
        Superstructure.manualMode = false;
        Light.Color ittifakRengi = kirmiziIttifak() ? Light.Color.RED : Light.Color.BLUE;
        Superstructure.initLight(ittifakRengi);

        while (opModeInInit()) {
            Superstructure.initLight(ittifakRengi);
            telemetry.addLine("Hazır. Başlat'a bas.");
            telemetry.update();
        }
        if (isStopRequested()) return;

        otonom();

        // Otonom bitti: her şeyi durdur, konumu kaydet, süre bitene kadar yerinde dur.
        Superstructure.stopSystem();
        Superstructure.flywheelIdleMode = false;
        Superstructure.flywheel.setSetpointRPM(0.0);
        while (opModeIsActive()) {
            donguBasi();
            donguSonu();
        }
        sonPoz = follower.pose();
        Superstructure.vision.stop();
    }

    // =====================================================================
    //                    SÜRÜŞ FONKSİYONLARI
    // =====================================================================

    /** Robotun baktığı yöne doğru verilen inç kadar ileri gider. */
    public void ileriGit(double inc) {
        Pose p = follower.pose();
        double h = p.heading();
        git(new Pose(p.x() + inc * Math.cos(h), p.y() + inc * Math.sin(h), h));
    }

    /** Verilen inç kadar geri gider (robotun yönü değişmez). */
    public void geriGit(double inc) {
        ileriGit(-inc);
    }

    /** Robotun sağına doğru yengeç gibi kayar (mecanum). */
    public void sagaKay(double inc) {
        Pose p = follower.pose();
        double h = p.heading();
        git(new Pose(p.x() + inc * Math.sin(h), p.y() - inc * Math.cos(h), h));
    }

    /** Robotun soluna doğru yengeç gibi kayar (mecanum). */
    public void solaKay(double inc) {
        sagaKay(-inc);
    }

    /** Sahada verilen noktaya gider ve verilen açıya döner. */
    public void konumaGit(double x, double y, double derece) {
        git(new Pose(x, y, Math.toRadians(derece)));
    }

    /** Olduğu yerde sola (saat yönünün tersine) döner. */
    public void solaDon(double derece) {
        aciyaDon(Math.toDegrees(follower.pose().heading()) + derece);
    }

    /** Olduğu yerde sağa (saat yönünde) döner. */
    public void sagaDon(double derece) {
        aciyaDon(Math.toDegrees(follower.pose().heading()) - derece);
    }

    /** Olduğu yerde sahaya göre verilen açıya döner (0 = sağ, 90 = ileri). */
    public void aciyaDon(double derece) {
        double hedef = Math.toRadians(derece);
        Pose p = follower.pose();
        follower.hold(new Pose(p.x(), p.y(), hedef));
        ElapsedTime sure = new ElapsedTime();
        while (opModeIsActive() && sure.seconds() < DONUS_ZAMAN_ASIMI_SN) {
            donguBasi();
            double hata = Math.toDegrees(aciFarki(hedef, follower.pose().heading()));
            if (Math.abs(hata) < DONUS_TOLERANS_DERECE) break;
            donguSonu();
        }
    }

    // =====================================================================
    //                    ATIŞ FONKSİYONLARI
    // =====================================================================

    /** Limelight ile hedefe döner, flywheel hazır olunca topları atar. */
    public void atisYap() {
        atisYap(ATIS_SURESI_SN);
    }

    /** atisYap() ile aynı, ama kaç saniye top atılacağını sen seçersin. */
    public void atisYap(double atisSuresiSn) {
        ElapsedTime toplam = new ElapsedTime();
        ElapsedTime besleme = new ElapsedTime();
        boolean beslemeBasladi = false;
        boolean eskiManualMode = Superstructure.manualMode;

        while (opModeIsActive() && toplam.seconds() < ATIS_ZAMAN_ASIMI_SN) {
            donguBasi();

            // Yedek plan: hedef bulunamazsa sabit RPM ile, kilit beklemeden at.
            if (!Superstructure.manualMode && toplam.seconds() > KILITSIZ_ATIS_SN
                    && !Superstructure.isLocked()) {
                Superstructure.manualMode = true;
            }

            Superstructure.setShootSystem();

            // Limelight hedef görüyorsa şasiyi hedefe çevir.
            double donus = Superstructure.aiming ? Superstructure.aimTurn : 0.0;
            ManualDrive.driveOrHold(follower, new DrivePowers(0.0, 0.0, donus));

            boolean besliyor = (Superstructure.manualMode || Superstructure.isLocked())
                    && Superstructure.flywheel.IsAtSetpoint()
                    && Superstructure.gate.isOpen();
            if (besliyor && !beslemeBasladi) {
                beslemeBasladi = true;
                besleme.reset();
            }
            if (beslemeBasladi && besleme.seconds() > atisSuresiSn) break;

            donguSonu();
        }

        Superstructure.stopSystem();
        Superstructure.manualMode = eskiManualMode;
        ManualDrive.driveOrHold(follower, DrivePowers.zero());
    }

    // =====================================================================
    //                    INTAKE ve KOL FONKSİYONLARI
    // =====================================================================

    /** Intake kolunu aşağı indirir (top toplama pozisyonu). */
    public void kolIndir() {
        Superstructure.intake.armDown();
        bekle(KOL_HAREKET_SURESI_SN);
    }

    /** Intake kolunu yukarı kaldırır. */
    public void kolKaldir() {
        Superstructure.intake.armUp();
        bekle(KOL_HAREKET_SURESI_SN);
    }

    /** Intake'i çalıştırır; intakeDurdur() çağrılana kadar çalışmaya devam eder. */
    public void intakeBaslat() {
        Superstructure.startIntake();
    }

    /** Intake'i ve feeder'ı durdurur. */
    public void intakeDurdur() {
        Superstructure.stopSystem();
    }

    /** Takılan topu çıkarmak için intake'i ters çevirir, verilen süre sonra durdurur. */
    public void intakeTersCevir(double saniye) {
        Superstructure.reverseIntake();
        bekle(saniye);
        Superstructure.stopSystem();
    }

    /** Intake çalışırken ileri gider, sonra intake'i durdurur. */
    public void toplayarakIleriGit(double inc) {
        intakeBaslat();
        ileriGit(inc);
        bekle(0.3); // son topun içeri girmesi için
        intakeDurdur();
    }

    // =====================================================================
    //                    YARDIMCI FONKSİYONLAR
    // =====================================================================

    /** Robot hiçbir şey yapmadan verilen saniye kadar bekler. */
    public void bekle(double saniye) {
        ElapsedTime sure = new ElapsedTime();
        while (opModeIsActive() && sure.seconds() < saniye) {
            donguBasi();
            donguSonu();
        }
    }

    /** Derece cinsinden kolayca konum yazmak için: poz(56, 7, 90) */
    public static Pose poz(double x, double y, double derece) {
        return new Pose(x, y, Math.toRadians(derece));
    }

    // ---------------- İç işler (öğrencilerin değiştirmesine gerek yok) ----------------

    /** Robotu verilen konuma düz bir çizgiyle götürür, varınca orada tutar. */
    private void git(Pose hedef) {
        Pose baslangic = follower.pose();
        if (baslangic.distance(hedef) < 0.5) {
            aciyaDon(Math.toDegrees(hedef.heading()));
            return;
        }
        Path yol = Paths.line(baslangic, hedef).linear(baslangic, hedef);
        follower.follow(yol);

        ElapsedTime sure = new ElapsedTime();
        // Yol bitene kadar bekle (bitince Pedro hedef noktada robotu tutar).
        while (opModeIsActive() && follower.following()
                && sure.seconds() < SURUS_ZAMAN_ASIMI_SN) {
            donguBasi();
            donguSonu();
        }
        // Robotun hedefte tam durması için kısa bir süre daha bekle.
        ElapsedTime oturma = new ElapsedTime();
        while (opModeIsActive() && follower.isBusy() && oturma.seconds() < 0.5) {
            donguBasi();
            donguSonu();
        }
        if (follower.following()) {
            // Zaman aşımı: olduğu yerde dur.
            follower.hold(follower.pose());
        }
    }

    /** Her döngünün başında: sensörleri oku. */
    private void donguBasi() {
        Superstructure.read();
    }

    /** Her döngünün sonunda: sürüşü ve mekanizmaları güncelle, telemetri gönder. */
    private void donguSonu() {
        follower.update();
        Superstructure.updateLight();
        Superstructure.periodic();
        Superstructure.write();

        telemetry.addData("x", follower.pose().x());
        telemetry.addData("y", follower.pose().y());
        telemetry.addData("açı", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("hedef görülüyor", Superstructure.vision.tv);
        telemetry.addData("kilitli", Superstructure.isLocked());
        telemetry.addData("RPM", Superstructure.flywheel.getShooterRPM());
        telemetry.update();
    }

    private static double aciFarki(double a, double b) {
        double d = a - b;
        while (d > Math.PI) d -= 2 * Math.PI;
        while (d < -Math.PI) d += 2 * Math.PI;
        return d;
    }
}

package org.firstinspires.ftc.teamcode.red.autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.lib.OtonomTemel;
import org.firstinspires.ftc.teamcode.subsystems.Superstructure;

@Autonomous(name = "kirmiziTipFlower", group = "Autonomous")
public class kirmiziTipFlower extends OtonomTemel {

    @Override
    protected Pose baslangicPozu() {
        return poz(56, 7, 90);   // x, y (inç), açı (derece)
    }

    @Override
    protected boolean kirmiziIttifak() {
        return true;
    }

    @Override
    protected void otonom() {
        ileriGit(3);
        atisYap(); // İlk haznedekileri attı
        konumaGit(25,48,180);
        kolIndir();
        intakeBaslat();
        ileriGit(8.5,2);
        bekle(1.5);
        geriGit(8.5); // Flowerdan topu aldı
        bekle(0.5);
        intakeDurdur();
        kolKaldir();
    //    konumaGit(32,24,45); // Apriltag kontrolü için
    //    bekle(0.2);   // kamera tag'i birkaç kare görsün
    //    ulastiMi();   // önceki adımlar bitsin, sonra tag'e bak
    //    if (Superstructure.vision.seesTag(34,35,36,37)) {
    //        atisYap();
    //    }
    //    else {
            aciyaDon(270);
            konumaGit(30,48,270);
            ulastiMi();
            konumaGit(30,120,270);
            ulastiMi();
            konumaGit(40,120,300);
            ulastiMi();
            atisYap();
     // }
        aciyaDon(90);
        konumaGit(48,118,90);
        kolIndir();
        intakeBaslat();
        ileriGit(9,2);
        bekle(1.5);
        geriGit(10);
        intakeDurdur();
        kolKaldir();
        konumaGit(40,125,300);
        bekle(1);
        atisYap();
        konumaGit(32,125,90);
        aciyaDon(90);
        konumaGit(32,60,90);
        ulastiMi();
        solaKay(9,4);
        ulastiMi();
        ileriGit(5,4);
    }
}
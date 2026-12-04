package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.OtonomTemel;

/**
 * ÖRNEK OTONOM (KIRMIZI)
 * Mesafeler örnektir: sahada test edip kendi değerlerinizi yazın.
 */
@Autonomous(name = "kirmiziOrnekOtonom", group = "Autonomous")
public class kirmiziOrnekOtonom extends OtonomTemel {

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
        atisYap();
        konumaGit(25,48,180);
        intakeBaslat();
        bekle(2);
        intakeDurdur();
//        kolIndir();
//        ileriGit(3);
        konumaGit(40,125,300);
        atisYap();
        konumaGit(11,122,0);

    }
}

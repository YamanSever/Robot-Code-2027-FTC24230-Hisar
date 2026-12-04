package org.firstinspires.ftc.teamcode.blue.autonomous;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.auto.OtonomTemel;

/**
 * ÖRNEK OTONOM (MAVİ)
 * Kırmızı otonomun aynası: x yerine (144 - x), açı yerine (180 - açı).
 * Mesafeler örnektir: sahada test edip kendi değerlerinizi yazın.
 */
@Autonomous(name = "maviOrnekOtonom", group = "Autonomous")
public class maviOrnekOtonom extends OtonomTemel {

    @Override
    protected Pose baslangicPozu() {
        return poz(88, 7, 90);
    }

    @Override
    protected boolean kirmiziIttifak() {
        return false;
    }

    @Override
    protected void otonom() {
        // 1) Ön yüklemeyi at
        ileriGit(3);
        atisYap();

        // 2) Yerdeki topları topla
        kolIndir();
        toplayarakIleriGit(20);
        kolKaldir();

        // 3) Geri dön ve tekrar at
        geriGit(20);
        atisYap();

        // 4) Park et
        konumaGit(134, 92, 180);
    }
}

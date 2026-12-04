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
        ileriGit(3).timeout(1.5);
        atisYap().timeout(6);

        // 2) Yerdeki topları topla (en fazla 3 sn sür, varamazsa bırak)
        kolIndir();
        toplayarakIleriGit(20).timeout(3);
        kolKaldir();

        // 3) Geri dön ve tekrar at
        geriGit(20).timeout(3);
        if (!ulastiMi()) {
            // Geri dönüş yarım kaldı (örneğin bir robota çarptı): biraz bekle, sonra at.
            bekle(0.5);
        }
        atisYap().timeout(5);

        // 4) Park et
        konumaGit(134, 92, 180).timeout(4);
    }
}

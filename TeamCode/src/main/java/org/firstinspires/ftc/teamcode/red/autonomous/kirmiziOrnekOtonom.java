package org.firstinspires.ftc.teamcode.red.autonomous;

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
        konumaGit(10, 92, 0).timeout(4);
    }
}

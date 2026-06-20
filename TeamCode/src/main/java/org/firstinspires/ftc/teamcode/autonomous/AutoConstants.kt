package org.firstinspires.ftc.teamcode.autonomous

import com.bylazar.configurables.annotations.Configurable
import com.qualcomm.robotcore.hardware.PIDFCoefficients

object AutoConstants {

    @Configurable
    object Tunables {
        @JvmField
        var b = 2.0
        @JvmField
        var zeta = 0.7
    }
}
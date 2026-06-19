package org.firstinspires.ftc.teamcode.autonomous

import com.bylazar.configurables.annotations.Configurable
import com.qualcomm.robotcore.hardware.PIDFCoefficients

object AutoConstants {

    @Configurable
    object Tunables {
        @JvmField
        var driveCoefficients = PIDFCoefficients(0.5, 0.0, 0.0, 0.0)
        @JvmField
        var turnCoefficients = PIDFCoefficients(0.5, 0.0, 0.0, 0.0)
    }
}
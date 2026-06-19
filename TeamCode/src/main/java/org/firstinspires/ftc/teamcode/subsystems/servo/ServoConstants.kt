package org.firstinspires.ftc.teamcode.subsystems.servo

import com.bylazar.configurables.annotations.Configurable
import com.seattlesolvers.solverslib.hardware.motors.CRServoEx
import org.firstinspires.ftc.teamcode.utils.Angle

object ServoConstants {
    object PhysicalLimits {
        val MAX_ANGLE = Angle.fromDegrees(270.0)
        val MIN_ANGLE = Angle.fromDegrees(0.0)
    }

    @Configurable
    object Configuration {
        @JvmField
        var inverted = false

        var runMode = CRServoEx.RunMode.RawPower
    }
}
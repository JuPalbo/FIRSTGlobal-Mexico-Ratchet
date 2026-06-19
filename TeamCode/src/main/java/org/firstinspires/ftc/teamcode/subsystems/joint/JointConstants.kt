package org.firstinspires.ftc.teamcode.subsystems.joint

import com.bylazar.configurables.annotations.Configurable
import com.qualcomm.robotcore.hardware.DcMotor
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.hardware.PIDFCoefficients
import com.seattlesolvers.solverslib.hardware.motors.Motor
import org.firstinspires.ftc.teamcode.utils.Angle

object JointConstants {

    object Identification {
        const val JOINT_MOTOR_ID = "jointMotor"
    }

    object PhysicalLimits {
        const val COUNTS_PER_REV = 288
        const val GEAR_RATIO = 1.0
        val MAX_LIMIT = Angle.fromDegrees(90.0)
        val MIN_LIMIT = Angle.fromDegrees(0.0)
    }

    object Control {
        val ANGLE_TOLERANCE = Angle.fromDegrees(1.5)
    }

    @Configurable
    object Tunables {
        @JvmField
        var pidfCoefficients = PIDFCoefficients(0.1, 0.0, 0.0, 0.0)
        @JvmField
        var pCoefficient = 0.01
    }

    @Configurable
    object Configuration {
        @JvmField
        var direction = DcMotorSimple.Direction.FORWARD
        val zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE

        val runMode = DcMotor.RunMode.RUN_TO_POSITION
    }
}
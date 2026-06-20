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
        const val JOINT_FOLLOWER_ID = "jointFMotor"
    }

    @Configurable
    object Tunables {
        @JvmField
        var pidfCoefficients = PIDFCoefficients(0.03, 0.0, 0.001, 0.0)
        @JvmField
        var targetAngle = 0.0
    }

    @Configurable
    object Configuration {
        @JvmField
        var direction = DcMotorSimple.Direction.REVERSE
        val zeroPowerBehavior = DcMotor.ZeroPowerBehavior.BRAKE

        val runMode = DcMotor.RunMode.RUN_WITHOUT_ENCODER
    }
}
package org.firstinspires.ftc.teamcode.subsystems.joint

import android.graphics.Paint
import androidx.core.util.Supplier
import com.qualcomm.hardware.motors.RevRoboticsCoreHexMotor
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.PIDFCoefficients
import com.seattlesolvers.solverslib.command.Command
import com.seattlesolvers.solverslib.command.RunCommand
import com.seattlesolvers.solverslib.command.SubsystemBase
import com.seattlesolvers.solverslib.controller.PIDFController
import com.seattlesolvers.solverslib.hardware.motors.Motor
import com.seattlesolvers.solverslib.hardware.motors.MotorEx
import org.firstinspires.ftc.teamcode.utils.Angle
import org.firstinspires.ftc.teamcode.subsystems.joint.JointConstants.PhysicalLimits.MAX_LIMIT
import org.firstinspires.ftc.teamcode.subsystems.joint.JointConstants.PhysicalLimits.MIN_LIMIT
import org.firstinspires.ftc.teamcode.utils.constants.RobotConstants.Telemetry.pTelemetry
import java.lang.reflect.GenericArrayType
import java.util.function.BooleanSupplier
import kotlin.math.abs


class Joint(private val hardwareMap: HardwareMap): SubsystemBase() {

    private lateinit var jointMotor: DcMotorEx

    private var targetAngle: Angle = Angle.fromDegrees(0.0)

    init {
        configureMotor()
    }

    override fun periodic() {
        updateTunables().schedule()
    }

    private fun setAngle(angle: Angle) {
        val clampedAngleRotations = angle.rotations.coerceIn(MIN_LIMIT.rotations, MAX_LIMIT.rotations)

        targetAngle = Angle.fromRotations(clampedAngleRotations)

        val transformedAngle = clampedAngleRotations.times(JointConstants.PhysicalLimits.GEAR_RATIO)

        val angleInTicks = transformedAngle * JointConstants.PhysicalLimits.COUNTS_PER_REV

        jointMotor.targetPosition = angleInTicks.toInt()
    }

    fun setAngleCMD(angle: Angle): Command {
        return RunCommand({
            setAngle(angle)
        })
            .addRequirements(this)
            .interruptOn(isAtTargetPosition())
    }

    private fun getAngle(): Double {
        return jointMotor.currentPosition / JointConstants.PhysicalLimits.COUNTS_PER_REV / JointConstants.PhysicalLimits.GEAR_RATIO
    }

    fun getAngleError(): Double {
        return abs(targetAngle.rotations.minus(getAngle()))
    }
    fun isAtTargetPosition(): BooleanSupplier {
        return { getAngleError() < JointConstants.Control.ANGLE_TOLERANCE.rotations }
    }

    fun logTelemetry() {
        pTelemetry.addData("Arm Position", getAngle())
        pTelemetry.addData("Arm Position error", getAngleError())
        pTelemetry.addData("At target position", isAtTargetPosition().asBoolean)
    }

    private fun updateTunables(): Command {
        return RunCommand({
            jointMotor.setPositionPIDFCoefficients(JointConstants.Tunables.pCoefficient)

            jointMotor.direction = JointConstants.Configuration.direction
        })
    }

    private fun configureMotor() {
        jointMotor = hardwareMap.get(DcMotorEx::class.java, JointConstants.Identification.JOINT_MOTOR_ID)
        jointMotor.mode = JointConstants.Configuration.runMode
        jointMotor.direction = JointConstants.Configuration.direction
        jointMotor.zeroPowerBehavior = JointConstants.Configuration.zeroPowerBehavior
        jointMotor.setPositionPIDFCoefficients(JointConstants.Tunables.pCoefficient)
    }
}
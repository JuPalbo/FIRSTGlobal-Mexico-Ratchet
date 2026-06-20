package org.firstinspires.ftc.teamcode.subsystems.joint

import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.HardwareMap
import com.seattlesolvers.solverslib.command.Command
import com.seattlesolvers.solverslib.command.InstantCommand
import com.seattlesolvers.solverslib.command.RunCommand
import com.seattlesolvers.solverslib.command.SubsystemBase
import com.seattlesolvers.solverslib.controller.PIDFController
import org.firstinspires.ftc.teamcode.subsystems.joint.JointConstants.Tunables.targetAngle
import org.firstinspires.ftc.teamcode.utils.constants.RobotConstants.Telemetry.pTelemetry


class Joint(private val hardwareMap: HardwareMap): SubsystemBase() {

    private lateinit var jointMotor: DcMotorEx

    private lateinit var jointFollowerMotor: DcMotorEx

    private val controller: PIDFController = PIDFController(JointConstants.Tunables.pidfCoefficients)

    init {
        configureMotor()
    }

    override fun periodic() {
        updateTunables().schedule()
        val power = controller.calculate(jointMotor.currentPosition.toDouble(), targetAngle)
        jointMotor.power = power
        jointFollowerMotor.power = power
    }

    private fun setAngle(ticks: Double) {
        targetAngle = ticks
    }

    private fun modifyAngleBy(value: Double) {
        targetAngle += value
    }

    fun setAngleCMD(ticks: Double): Command {
        return InstantCommand({setAngle(ticks) }, this)
    }

    fun modifyAngleCMD(ticks: Double): Command {
        return InstantCommand({ modifyAngleBy(ticks)}, this)
    }

    fun logTelemetry() {
        pTelemetry.addData("Lead Arm ticks", jointMotor.currentPosition)
        pTelemetry.addData("Follower Arm ticks", jointFollowerMotor.currentPosition)
    }

    private fun updateTunables(): Command {
        return RunCommand({
            controller.setPIDF(
                JointConstants.Tunables.pidfCoefficients.p,
                JointConstants.Tunables.pidfCoefficients.i,
                JointConstants.Tunables.pidfCoefficients.d,
                JointConstants.Tunables.pidfCoefficients.f,
            )
            jointMotor.direction = JointConstants.Configuration.direction
        })
    }

    private fun configureMotor() {
        jointMotor = hardwareMap.get(DcMotorEx::class.java, JointConstants.Identification.JOINT_MOTOR_ID)
        jointMotor.mode = JointConstants.Configuration.runMode
        jointMotor.direction = JointConstants.Configuration.direction
        jointMotor.zeroPowerBehavior = JointConstants.Configuration.zeroPowerBehavior
        jointMotor.power = 0.0

        jointFollowerMotor = hardwareMap.get(DcMotorEx::class.java, JointConstants.Identification.JOINT_FOLLOWER_ID)
        jointFollowerMotor.mode = JointConstants.Configuration.runMode
        jointFollowerMotor.direction = JointConstants.Configuration.direction
        jointFollowerMotor.zeroPowerBehavior = JointConstants.Configuration.zeroPowerBehavior
        jointFollowerMotor.power = 0.0
    }
}
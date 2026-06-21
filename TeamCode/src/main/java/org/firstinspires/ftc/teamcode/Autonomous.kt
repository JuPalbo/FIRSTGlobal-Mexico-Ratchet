package org.firstinspires.ftc.teamcode

import com.seattlesolvers.solverslib.command.CommandOpMode
import com.seattlesolvers.solverslib.command.InstantCommand
import com.seattlesolvers.solverslib.command.SequentialCommandGroup
import com.seattlesolvers.solverslib.command.WaitCommand
import com.seattlesolvers.solverslib.gamepad.GamepadEx
import com.seattlesolvers.solverslib.kinematics.wpilibkinematics.ChassisSpeeds
import org.firstinspires.ftc.teamcode.utils.Alliance
import com.qualcomm.robotcore.eventloop.opmode.Autonomous
import com.seattlesolvers.solverslib.geometry.Pose2d

@Autonomous(name = "One Ring Auto", group = "Auto")
class Autonomous(): CommandOpMode() {

    lateinit var controller: GamepadEx
    lateinit var robot: Robot

    var forwardVelocity: Double = 0.0
    var lateralVelocity: Double = 0.0

    override fun initialize() {
        super.reset()
        controller = GamepadEx(gamepad1)
        robot = Robot(Alliance.BLUE, hardwareMap, telemetry ,controller)
        robot.initAuto(Pose2d())

        SequentialCommandGroup(
            InstantCommand({ backwardSlow() }),
            WaitCommand(1000),
            InstantCommand({ turnOff() }),
            WaitCommand(500),
            robot.joint.setAngleWithVelocityMultiplierCMD(400.0, 0.5)
        ).schedule()
    }

    override fun run() {
        robot.run()
        robot.drive.runVelocity(ChassisSpeeds(
            forwardVelocity, 0.0, lateralVelocity
        ))
    }

    fun turnOff() {
        forwardVelocity = 0.0
        lateralVelocity = 0.0
    }

    fun backwardSlow() {
        forwardVelocity = -0.7
    }
}
package org.firstinspires.ftc.teamcode

import com.seattlesolvers.solverslib.command.CommandOpMode
import com.seattlesolvers.solverslib.gamepad.GamepadEx
import com.seattlesolvers.solverslib.geometry.Pose2d
import org.firstinspires.ftc.teamcode.autonomous.RamseteCMD
import org.firstinspires.ftc.teamcode.autonomous.Trajectories
import org.firstinspires.ftc.teamcode.utils.Alliance

open class Autonomous(private val startingPose: Pose2d, private val alliance: Alliance): CommandOpMode() {

    lateinit var controller: GamepadEx
    lateinit var robot: Robot

    override fun initialize() {
        super.reset()
        controller = GamepadEx(gamepad1)
        robot = Robot(alliance, hardwareMap, telemetry ,controller)
        robot.initAuto(startingPose)

        val firstSampleTrajectory = Trajectories.FIRST_SAMPLE

        val autonomousCMD = RamseteCMD(robot.drive, firstSampleTrajectory)

        schedule(autonomousCMD)
    }

    override fun run() {
        robot.run()
    }

    override fun end() {
        robot.onEnd()
    }
}
package org.firstinspires.ftc.teamcode

import com.seattlesolvers.solverslib.command.Command
import com.seattlesolvers.solverslib.command.CommandOpMode
import com.seattlesolvers.solverslib.command.SequentialCommandGroup
import com.seattlesolvers.solverslib.gamepad.GamepadEx
import com.seattlesolvers.solverslib.geometry.Pose2d
import org.firstinspires.ftc.teamcode.autonomous.RamseteCMD
import org.firstinspires.ftc.teamcode.autonomous.Trajectories
import org.firstinspires.ftc.teamcode.utils.Alliance

@com.qualcomm.robotcore.eventloop.opmode.Autonomous(name = "STD Auto", group = "Auto")
class Autonomous(): CommandOpMode() {

    lateinit var controller: GamepadEx
    lateinit var robot: Robot

    override fun initialize() {
        super.reset()
        controller = GamepadEx(gamepad1)
        robot = Robot(Alliance.BLUE, hardwareMap, telemetry ,controller)

        SequentialCommandGroup().schedule()
    }

    override fun run() {
        robot.run()
    }
}
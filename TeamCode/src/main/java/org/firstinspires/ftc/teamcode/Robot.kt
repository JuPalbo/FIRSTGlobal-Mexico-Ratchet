package org.firstinspires.ftc.teamcode

import com.qualcomm.robotcore.hardware.HardwareMap
import com.seattlesolvers.solverslib.command.Robot
import com.seattlesolvers.solverslib.gamepad.GamepadEx
import com.seattlesolvers.solverslib.geometry.Pose2d
import org.firstinspires.ftc.teamcode.subsystems.gyroscope.RevHubImu
import org.firstinspires.ftc.teamcode.subsystems.tankdrive.TankDrive
import org.firstinspires.ftc.teamcode.utils.Alliance
import org.firstinspires.ftc.teamcode.utils.Angle

class Robot(private val alliance: Alliance, private val hardwareMap: HardwareMap, private val controller: GamepadEx): Robot() {

    /* Declare your subsystems here */
    private lateinit var imu: RevHubImu
    private lateinit var drive: TankDrive

    /* Call the subsystemInitialization method, done in class init */
    init {
        subsystemInitialization()
    }

    /* Initialize your subsystems here */
    fun subsystemInitialization() {
        imu = RevHubImu(hardwareMap)
        drive = TankDrive(hardwareMap, imu.getYaw(), Pose2d())
    }

    /* Initialize your teleop controller commands here, set Chassis alliance */
    fun initTeleOp() {
        // TODO Set drive's default command
    }

    /* Initialize your auto commands here, set chassis alliance and starting pose */
    fun initAuto() {
        // TODO Set starting position auto
    }

    /* When the teleop ends, declare what to do */
    fun onEnd() {}
}
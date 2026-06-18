package org.firstinspires.ftc.teamcode

import com.qualcomm.robotcore.hardware.HardwareMap
import com.seattlesolvers.solverslib.command.Robot
import com.seattlesolvers.solverslib.gamepad.GamepadEx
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
        drive = TankDrive(hardwareMap, imu.getYaw())
    }

    /* Initialize your teleop controller commands here, set Chassis alliance */
    fun initTeleOp() {
        drive.defaultCommand = drive.arcadeDriveCommand(
            { controller.leftY },
            { controller.rightX }
        )
    }

    /* Initialize your auto commands here, set chassis alliance and starting pose */
    fun initAuto() {}

    /* When the teleop ends, declare what to do */
    fun onEnd() {}
}
package org.firstinspires.ftc.teamcode.subsystems.gyroscope

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot

class RevHubImuConstants {

    object Identification {
        const val IMU_ID = "imu"
    }

    object OrientationRobot {
        private val logoFacingDirection = RevHubOrientationOnRobot.LogoFacingDirection.UP
        private val usbFacingDirection = RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD

        val revHubOrientationRobot = RevHubOrientationOnRobot(
            logoFacingDirection, usbFacingDirection
        )
    }
}
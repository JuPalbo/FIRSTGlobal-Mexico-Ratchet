@file:Suppress("JoinDeclarationAndAssignment")

package org.firstinspires.ftc.teamcode.subsystems.gyroscope

import androidx.core.util.Supplier
import org.firstinspires.ftc.teamcode.utils.constants.RobotConstants.Telemetry.pTelemetry
import com.qualcomm.robotcore.hardware.HardwareMap
import com.qualcomm.robotcore.hardware.IMU
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit
import org.firstinspires.ftc.teamcode.utils.Angle

class RevHubImu(private val hardwareMap: HardwareMap) {

    private lateinit var imu: IMU

    init {
        imuConfig()
    }

    fun getYaw(): Supplier<Angle> {
        return { Angle.fromRadians(imu.robotYawPitchRollAngles.getYaw(AngleUnit.RADIANS)) }
    }

    fun logTelemetry() {
        pTelemetry.addData("Angle", getYaw().get().radians)
    }

    private fun imuConfig() {
        imu = hardwareMap.get(IMU::class.java, RevHubImuConstants.Identification.IMU_ID)
        imu.initialize(IMU.Parameters(
            RevHubImuConstants.OrientationRobot.revHubOrientationRobot)
        )
        imu.resetYaw()
    }
}
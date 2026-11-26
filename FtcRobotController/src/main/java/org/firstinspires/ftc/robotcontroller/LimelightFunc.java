//This script is built off of SensorLimelight3A.java
package org.firstinspires.ftc.robotcontroller;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.math.BigDecimal;
import java.util.List;

@TeleOp(name = "Limelight Function", group = "Test")
public class LimelightFunc extends LinearOpMode {

    private Limelight3A limelight;

    @Override
    public void runOpMode() throws InterruptedException
    {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        telemetry.setMsTransmissionInterval(11);
        limelight.pipelineSwitch(0);
        limelight.start();

        waitForStart();

        while (opModeIsActive()) {
            telemetry.addData("Bot Position", getRobotPos(0, 0, 0));
            telemetry.update();
        }
        limelight.stop();
    }

    public Pose getRobotPos(double aprilPosX, double aprilPosY, double aprilAngle)
    {
        LLResult result = limelight.getLatestResult();

        if(result.isValid()) {
            // Access fiducial results
            List<LLResultTypes.FiducialResult> fiducialResults = result.getFiducialResults();
            for (LLResultTypes.FiducialResult fr : fiducialResults) {
                return new Pose(
                        twoDecimals(Math.abs(aprilPosX - result.getTx())), //X position
                        twoDecimals(Math.abs(aprilPosY - result.getTy())), //Y position
                        twoDecimals(Math.abs(aprilAngle - result.getTyNC()))); //Angle
            }
        }
        return null;
    }

    public double twoDecimals(double num)
    {
        return (double)((int) num) + ((int) num * 100.0)/100;
    }
}

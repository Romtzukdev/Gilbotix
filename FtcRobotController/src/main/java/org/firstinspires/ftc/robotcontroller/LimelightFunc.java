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
import java.util.Map;

@TeleOp(name = "Limelight Function", group = "Test")
public class LimelightFunc extends LinearOpMode {
    //TODO: put here the location of each id on the map
    private final Map<Integer, double[]> idPos = Map.ofEntries(
            Map.entry(30, new double[]{0, 0, 0}) //Index 0: X, Index 1: Y, Index 2: Angle
    );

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
            telemetry.addData("Bot Position", getRobotPos());
            telemetry.update();
        }
        limelight.stop();
    }

    public Pose getRobotPos()
    {
        LLResult result = limelight.getLatestResult();

        if(result.isValid()) {
            // Access fiducial results
            List<LLResultTypes.FiducialResult> fiducialResults = result.getFiducialResults();
            for (LLResultTypes.FiducialResult fr : fiducialResults) {
                //Gets the position
                double[] pos;
                if(idPos.get(fr.getFiducialId()) == null)
                    return null;
                else
                    pos = idPos.get(fr.getFiducialId());

                //Returns a Pose object
                return new Pose(
                        twoDecimals(Math.abs(pos[0] - result.getTx())), //X position
                        twoDecimals(Math.abs(pos[1] - result.getTy())), //Y position
                        twoDecimals(Math.abs(pos[2] - result.getTyNC()))); //Angle
            }
        }
        return null;
    }

    public double twoDecimals(double num)
    {
        return (double)((int) num) + ((int) num * 100.0)/100;
    }
}

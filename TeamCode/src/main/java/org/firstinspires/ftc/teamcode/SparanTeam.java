package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;


@TeleOp(name = "spartankaykeTeleOp", group = "LinearOpmode")
public class KaykeTelemetria extends LinearOpMode {
    private ElapsedTime runtime = new ElapsedTime();
    private DcMotorEx frontLeftDrive = null;
    private DcMotorEx backLeftDrive = null;
    private DcMotorEx frontRightDrive = null;
    private DcMotorEx backRightDrive = null;

    @Override
    public void runOpMode() {
        frontLeftDrive = hardwareMap.get(DcMotorEx.class, "frontLeftDrive");
        backLeftDrive = hardwareMap.get(DcMotorEx.class, "backLeftDrive");
        frontRightDrive = hardwareMap.get(DcMotorEx.class, "frontRightDrive");
        backRightDrive = hardwareMap.get(DcMotorEx.class, "backRightDrive");

        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        runtime.reset();

        while (opModeIsActive()) {
            double max;

            int posFL = frontLeftDrive.getCurrentPosition();
            int posFR = frontRightDrive.getCurrentPosition();


            double potência = -gamepad1.left_stick_y;
            double axial = -gamepad1.left_stick_y;
            double lateral = gamepad1.left_stick_x;
            double yaw = gamepad1.right_stick_x;

            double corrFL = frontLeftDrive.getCurrent(CurrentUnit.AMPS);
            double corrFR = frontRightDrive.getCurrent(CurrentUnit.AMPS);
            double corrBL = backLeftDrive.getCurrent(CurrentUnit.AMPS);
            double corrBR = backRightDrive.getCurrent(CurrentUnit.AMPS);

            double Totalcurrent = corrFL + corrFR + corrBL + corrBR;
            double frontLeftPower = axial + lateral + yaw;
            double frontRightPower = axial - lateral - yaw;
            double backLeftPower = axial - lateral + yaw;
            double backRightPower = axial + lateral - yaw;

            double averagespeed = (Math.abs(frontLeftDrive.getVelocity()) +
                    Math.abs(frontRightDrive.getVelocity()) +
                    Math.abs(backLeftDrive.getVelocity()) +
                    Math.abs(backRightDrive.getVelocity())) / 4.0;


            max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
            max = Math.max(max, Math.abs(backLeftPower));
            max = Math.max(max, Math.abs(backRightPower));

            if (max > 1.0) {
                frontLeftPower /= max;
                frontRightPower /= max;
                backLeftPower /= max;
                backRightPower /= max;
            }
            frontLeftDrive.setPower(frontLeftPower);
            frontRightDrive.setPower(frontRightPower);
            backLeftDrive.setPower(backLeftPower);
            backRightDrive.setPower(backRightPower);


            telemetry.addData("Status", "Run Time: " + runtime.toString());
            telemetry.addData("Potencia Axial (-1 a 1)", "%.2f", potência);
            telemetry.addData("Velocidade Media (ticks/s)", "%.1f", averagespeed);
            telemetry.addData("Corrente Total Tracao (A)", "%.2f", Totalcurrent);
            telemetry.addData("Potencia FL / FR", "%4.2f / %4.2f", frontLeftPower, frontRightPower);
            telemetry.addData("Potencia BL / BR", "%4.2f / %4.2f", backLeftPower, backRightPower);
            telemetry.addData("Posicao Ticks (FL / FR)", "%d / %d", posFL, posFR);
            telemetry.addData("Corrente (FL/FR/BL/BR)", "%.1fA / %.1fA / %.1fA / %.1fA", corrFL, corrFR, corrBL, corrBR);
            telemetry.update();
        }
    }
}

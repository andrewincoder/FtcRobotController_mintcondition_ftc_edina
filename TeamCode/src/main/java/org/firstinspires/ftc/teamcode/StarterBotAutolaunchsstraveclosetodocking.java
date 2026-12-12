/*
 * Copyright (c) 2026 Base 10 Assets, LLC
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of NAME nor the names of its contributors may be used to
 * endorse or promote products derived from this software without specific prior
 * written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR
 * TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF
 * THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/*
 * Autonomous file for the goBILDA StarterBot (BIOBUZZ season), MECANUM drive version.
 *
 * The robot starts against the wall, launches elements, strafes right, and then drives back.
 */
@Autonomous(name = "Auto Delay Launch and park(test)", group = "robot")
public class StarterBotAutolaunchsstraveclosetodocking extends LinearOpMode {

    public final int LAUNCHER_TARGET_VELOCITY = 1250;
    public final int LAUNCHER_MIN_VELOCITY = 1200;

    // How long to keep feeding elements into the launcher (seconds)
    public final double LAUNCH_DURATION = 10.0;
    // Safety: give up waiting for spin-up after this many seconds
    public final double SPINUP_TIMEOUT = 4.0;

    final double DRIVE_SPEED = 0.35;
    final double ROTATE_SPEED = 0.2;
    final double WHEEL_DIAMETER_MM = 96;
    final double ENCODER_TICKS_PER_REV = 537.7;
    final double TICKS_PER_MM = (ENCODER_TICKS_PER_REV / (WHEEL_DIAMETER_MM * Math.PI));
    final double TRACK_WIDTH_MM = 402;
    final double WHEEL_BASE_MM = 300;
    final double STRAFE_CORRECTION = 1.15;

    private final ElapsedTime driveTimer = new ElapsedTime();
    private final ElapsedTime waitTimer = new ElapsedTime();
    public final ElapsedTime robotDelay = new ElapsedTime();
    // Declare OpMode members.
    private DcMotor leftFrontDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;
    private CRServo windmillServo = null;


    @Override
    public void runOpMode() {
        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        windmillServo = hardwareMap.get(CRServo.class, "windmillServo");
        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.FORWARD);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.REVERSE);

        for (DcMotor m : driveMotors()) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setZeroPowerBehavior(BRAKE);
        }
        intake.setZeroPowerBehavior(BRAKE);
        launcher.setZeroPowerBehavior(BRAKE);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        windmillServo.setDirection(DcMotorSimple.Direction.FORWARD);

        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
        windmillServo.setPower(0);

        telemetry.addData("Status", "Initialized - ready to launch and strafe");
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {
            ElapsedTime timer = new ElapsedTime();

            // 1) Spin up the launcher and wait until it's fast enough
            sleep(10000);
                launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
                timer.reset();
                while (opModeIsActive()
                        && launcher.getVelocity() < LAUNCHER_MIN_VELOCITY
                        && timer.seconds() < SPINUP_TIMEOUT) {
                    telemetry.addData("Status", "Spinning up launcher");
                    telemetry.addData("Velocity", launcher.getVelocity());
                    telemetry.update();
                }

                // 2) Feed elements into the launcher for LAUNCH_DURATION seconds
                timer.reset();
                while (opModeIsActive() && timer.seconds() < LAUNCH_DURATION) {
                    launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);

                    if (launcher.getVelocity() > LAUNCHER_MIN_VELOCITY) {
                        windmillServo.setPower(1);
                        intake.setPower(-0.5);
                        leftIntakeServo.setPower(-0.5);
                        rightIntakeServo.setPower(-0.5);
                    } else {
                        windmillServo.setPower(0);
                        intake.setPower(0);
                        leftIntakeServo.setPower(0);
                        rightIntakeServo.setPower(0);
                    }

                    telemetry.addData("Status", "Launching");
                    telemetry.addData("Velocity", launcher.getVelocity());
                    telemetry.addData("Time left", "%.1f", LAUNCH_DURATION - timer.seconds());
                    telemetry.update();
                }

                // 3) Shut launcher and intake down
                windmillServo.setPower(0);
                intake.setPower(0);
                leftIntakeServo.setPower(0);
                rightIntakeServo.setPower(0);
                launcher.setVelocity(0);

                telemetry.addData("Status", "Launch complete! Driving forward 10mm...");
                telemetry.update();

            }


            // 4) Drive forward 10 mm
            drive(DRIVE_SPEED, -250, DistanceUnit.MM, 0.5);

            telemetry.addData("Status", "Strafing right...");
            telemetry.update();

            // 5) Strafe right 600 mm
            strafe(DRIVE_SPEED, -1100, DistanceUnit.MM, 0.5);

            telemetry.addData("Status", "Driving backward...");
            telemetry.update();

            // 6) Drive backward -610 mm to return to start position
            drive(DRIVE_SPEED, -180, DistanceUnit.MM, 0.5);

            telemetry.addData("Status", "Auto Complete! Returned to start.");
            telemetry.update();
        }


           private DcMotor[] driveMotors () {
        return new DcMotor[]{leftFrontDrive, rightFrontDrive, leftBackDrive, rightBackDrive};
    }

        private void setDriveTargetsRelative ( int lf, int rf, int lb, int rb, double speed){
        leftFrontDrive.setTargetPosition(leftFrontDrive.getCurrentPosition() + lf);
        rightFrontDrive.setTargetPosition(rightFrontDrive.getCurrentPosition() + rf);
        leftBackDrive.setTargetPosition(leftBackDrive.getCurrentPosition() + lb);
        rightBackDrive.setTargetPosition(rightBackDrive.getCurrentPosition() + rb);

        for (DcMotor m : driveMotors()) {
            m.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            m.setPower(speed);
        }
    }

        private double maxDriveErrorTicks () {
        double max = 0;
        for (DcMotor m : driveMotors()) {
            max = Math.max(max, Math.abs(m.getTargetPosition() - m.getCurrentPosition()));
        }
        return max;
    }

        boolean drive ( double speed, double distance, @NonNull DistanceUnit distanceUnit,
        double holdSeconds){
        final double TOLERANCE_MM = 10;
        int targetTicks = (int) (distanceUnit.toMm(distance) * TICKS_PER_MM);

        setDriveTargetsRelative(targetTicks, targetTicks, targetTicks, targetTicks, speed);

        driveTimer.reset();
        while (opModeIsActive()) {
            if (maxDriveErrorTicks() > (TOLERANCE_MM * TICKS_PER_MM)) {
                driveTimer.reset();
            }
            if (driveTimer.seconds() > holdSeconds) {
                break;
            }
            telemetry.addData("Status", "Driving");
            telemetry.addData("Front pos", "left (%d), right (%d)",
                    leftFrontDrive.getCurrentPosition(), rightFrontDrive.getCurrentPosition());
            telemetry.addData("Back pos", "left (%d), right (%d)",
                    leftBackDrive.getCurrentPosition(), rightBackDrive.getCurrentPosition());
            telemetry.update();
        }

        for (DcMotor m : driveMotors()) {
            m.setPower(0);
        }
        return true;
    }

        boolean strafe ( double speed, double distance, @NonNull DistanceUnit distanceUnit,
        double holdSeconds){
        final double TOLERANCE_MM = 10;
        int targetTicks = (int) (distanceUnit.toMm(distance) * TICKS_PER_MM * STRAFE_CORRECTION);

        setDriveTargetsRelative(targetTicks, -targetTicks, -targetTicks, targetTicks, speed);

        driveTimer.reset();
        while (opModeIsActive()) {
            if (maxDriveErrorTicks() > (TOLERANCE_MM * TICKS_PER_MM)) {
                driveTimer.reset();
            }
            if (driveTimer.seconds() > holdSeconds) {
                break;
            }
            telemetry.addData("Status", "Strafing");
            telemetry.update();
        }

        for (DcMotor m : driveMotors()) {
            m.setPower(0);
        }
        return true;
    }

        boolean rotate ( double speed, double angle, @NonNull AngleUnit angleUnit,
        double holdSeconds) {
            final double TOLERANCE_MM = 10;
            double targetMm = angleUnit.toRadians(angle) * ((TRACK_WIDTH_MM + WHEEL_BASE_MM) / 2.0);
            int leftTarget = (int) -(targetMm * TICKS_PER_MM);
            int rightTarget = (int) (targetMm * TICKS_PER_MM);

            setDriveTargetsRelative(leftTarget, rightTarget, leftTarget, rightTarget, speed);

            driveTimer.reset();
            while (opModeIsActive()) {
                if (maxDriveErrorTicks() > (TOLERANCE_MM * TICKS_PER_MM)) {
                    driveTimer.reset();
                }
                if (driveTimer.seconds() > holdSeconds) {
                    break;
                }
                telemetry.addData("Status", "Rotating");
                telemetry.update();
            }

            for (DcMotor m : driveMotors()) {
                m.setPower(0);
            }
            return true;


        }
}
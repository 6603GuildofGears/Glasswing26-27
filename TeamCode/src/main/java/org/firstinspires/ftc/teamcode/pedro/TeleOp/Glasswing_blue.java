package org.firstinspires.ftc.teamcode.pedro.TeleOp;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.pedro.ShotLeds;

import java.util.Arrays;

/*
 * ALL CONTROLS ON GAMEPAD 1 (field-centric drive by default; Back toggles robot-relative).
 *
 *   Sticks          drive / turn
 *   Dpad            inverse robot-relative drive (up = back, down = forward, left = strafe right, right = strafe left)
 *   Back            toggle field-centric / robot-relative drive
 *   Y               reset gyro heading (sets the field-centric "forward")
 *   A (hold)        slug: slower translation, turn speed unchanged
 *   B               toggle flower bar up/down
 *   Left bumper     intake in (also runs automatically while the flower bar is down)
 *   Left trigger    intake reverse (overrides the automatic intake)
 *
 * Intake distance sensor (hardware config name: "intakeDistance"): while intaking, the driver's controller
 * rumbles once a ball has been in range (under 3.5 in) for a short time. The sensor never stops the intake.
 */
@TeleOp(name = "Glasswing_blue", group = "Nitro")
public class Glasswing_blue extends LinearOpMode {

    static final double FLOWER_BAR_DOWN = 0.7;
    static final double FLOWER_BAR_UP   = 0.125;

    static final double DRIVE_SPEED = 1.0;
    static final double SLUG_SPEED = 0.25;
    // A stick command that speeds up (or reverses) by more than this ramps in halving steps (0.5, 0.75, 0.875, ... of the change) to limit voltage sag; anything else applies instantly
    static final double HARMONIC_RAMP_THRESHOLD = 0.5;
    static final double HARMONIC_RAMP_TIME_SEC = 0.1;
    static final int HARMONIC_RAMP_STEPS = 5; // 0.5, 0.75, 0.875, 0.9375, 0.96875, then full target
    // Measured peak rpm (FL 5186, BL 5186, FR 5314, BR 5229) matched to the slowest motor
    static final double DRIVE_SCALE_FL = 0.965;
    static final double DRIVE_SCALE_BL = 1.0;
    static final double DRIVE_SCALE_FR = 0.927;
    static final double DRIVE_SCALE_BR = 0.929;

    // Reverse pulse on stick release to cancel momentum
    static final double BRAKE_PULSE_POWER = 0.1;
    static final double BRAKE_PULSE_SEC = 0.25;
    static final double BRAKE_STOPPED_IN_PER_SEC = 2.0; // end the pulse early below this speed

    static final double INTAKE_IN_POWER = 1.0;
    static final double INTAKE_REVERSE_POWER = -0.25;
    static final double TRIGGER_THRESHOLD = 0.1;

    // ---- Intake distance sensor (ball detection) ----
    static final String DISTANCE_SENSOR_NAME = "intakeDistance";
    static final double DISTANCE_MAX_IN      = 12.0; // out-of-range readings are clipped to this
    static final double BALL_RANGE_IN        = 3.5;  // a reading closer than this means a ball is in front of the sensor
    static final double BALL_SEEN_RUMBLE_SEC = 0.125; // ball in range this long while intaking rumbles the controller

    // ---- Aim point flip (Pedro field coordinates, inches) ----
    // Pinpoint is zeroed at start, so Pedro pose = start pose + pinpoint offset rotated by the start heading
    static final double START_X_PEDRO = 126.0;
    static final double START_Y_PEDRO = 124.0;
    static final double START_HEADING_PEDRO_DEG = 180.0;
    static final double AIM_FLIP_Y = 70.0;           // robot Pedro y crossing this switches the aim point
    static final double AIM_X = 84.0;
    static final double AIM_Y_BEFORE_FLIP = 56.0;    // robot Pedro y above AIM_FLIP_Y (where we start)
    static final double AIM_Y_AFTER_FLIP = 79.0;     // robot Pedro y at or below AIM_FLIP_Y

        static final String PRISM_NAME = "prism";
        static final double LED_FULL_SEC = 1.0;           // sensor in range this long starts the green flash sequence

    @Override
    public void runOpMode() throws InterruptedException {
        // Drive motors
        DcMotor frontLeftMotor = hardwareMap.get(DcMotor.class, "frontLeftMotor");
        DcMotor backLeftMotor = hardwareMap.get(DcMotor.class, "backLeftMotor");
        DcMotor frontRightMotor = hardwareMap.get(DcMotor.class, "frontRightMotor");
        DcMotor backRightMotor = hardwareMap.get(DcMotor.class, "backRightMotor");

        // Intake
        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");
        Servo flowerBar = hardwareMap.get(Servo.class, "flowerBar");

        // Pinpoint
        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.resetPosAndIMU();

        // REV Control Hub internal IMU (hardware config name "imu"); set these to match how the hub is mounted
        IMU imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
        imu.resetYaw();

        // Motor directions
        frontLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        frontRightMotor.setDirection(DcMotor.Direction.FORWARD);
        backRightMotor.setDirection(DcMotor.Direction.REVERSE);

        intake.setDirection(DcMotor.Direction.FORWARD);
        flowerBar.setDirection(Servo.Direction.REVERSE);

        // Motor modes
        frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Brake when there is no drive input so the robot doesn't coast
        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Intake distance sensor (optional)
        DistanceSensor distanceSensor = hardwareMap.tryGet(DistanceSensor.class, DISTANCE_SENSOR_NAME);

        telemetry.addLine("Glasswing_blue ready");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        boolean bWasPressed = false;
        boolean flowerBarUp = true;
        ElapsedTime brakeTimer = new ElapsedTime();
        double[] lastPowers = new double[4]; // FL, BL, FR, BR
        boolean wasMoving = false;
        boolean fieldCentric = true;
        boolean backWasPressed = false;
        boolean braking = false;
        boolean stickDriveRamping = false;
        ElapsedTime driveRampTimer = new ElapsedTime();
        double[] appliedStick = new double[3]; // y, x, rx actually sent to the mixer
        double[] rampStart = new double[3];
        boolean rumbling = false;
        ElapsedTime ballSeenTimer = new ElapsedTime();
        // Prism LEDs (optional): green while a ball is held, else Artboard 0
        ShotLeds leds = new ShotLeds(hardwareMap.tryGet(GoBildaPrismDriver.class, PRISM_NAME), LED_FULL_SEC);

        while (opModeIsActive()) {
            pinpoint.update();

            // Driver controls
            double translateSpeed = gamepad1.a ? SLUG_SPEED : DRIVE_SPEED;
            double stickY = -gamepad1.left_stick_y * translateSpeed;
            double stickX = gamepad1.left_stick_x * translateSpeed;
            double stickRx = gamepad1.right_stick_x * DRIVE_SPEED;
            boolean hasStickInput = Math.abs(stickY) + Math.abs(stickX) + Math.abs(stickRx) > 0.01;
            double[] stickTarget = {stickY, stickX, stickRx};
            if (!hasStickInput) {
                stickDriveRamping = false;
                Arrays.fill(appliedStick, 0.0);
            } else {
                if (!stickDriveRamping) {
                    for (int i = 0; i < 3; i++) {
                        if (accelerationJump(appliedStick[i], stickTarget[i]) > HARMONIC_RAMP_THRESHOLD) {
                            System.arraycopy(appliedStick, 0, rampStart, 0, 3);
                            driveRampTimer.reset();
                            stickDriveRamping = true;
                            break;
                        }
                    }
                }
                if (stickDriveRamping && driveRampTimer.seconds() >= HARMONIC_RAMP_TIME_SEC) {
                    stickDriveRamping = false;
                }
                for (int i = 0; i < 3; i++) {
                    double out = stickTarget[i];
                    if (stickDriveRamping) {
                        double ramped = rampStart[i] + (stickTarget[i] - rampStart[i]) * harmonicRamp(driveRampTimer.seconds());
                        boolean slowing = stickTarget[i] * ramped >= 0 && Math.abs(stickTarget[i]) <= Math.abs(ramped);
                        if (!slowing) {
                            out = ramped;
                        }
                    }
                    appliedStick[i] = out;
                }
            }
            double y = appliedStick[0];
            double x = appliedStick[1];
            double rx = appliedStick[2];

            // Dpad drives inverse robot-relative: up = back, down = forward, left = strafe right, right = strafe left
            if (gamepad1.dpad_up) {
                y = -DRIVE_SPEED;
            } else if (gamepad1.dpad_down) {
                y = DRIVE_SPEED;
            }
            if (gamepad1.dpad_left) {
                x = DRIVE_SPEED;
            } else if (gamepad1.dpad_right) {
                x = -DRIVE_SPEED;
            }

            // Reset field heading
            if (gamepad1.y) {
                imu.resetYaw();
            }

            // Back button toggles field-centric / robot-relative drive
            boolean backPressed = gamepad1.back;
            if (backPressed && !backWasPressed) {
                fieldCentric = !fieldCentric;
            }
            backWasPressed = backPressed;

            double rotX = x;
            double rotY = y;
            if (fieldCentric) {
                double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
                rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
                rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);
            }

            // Strafing compensation
            rotX *= 1.1;

            // Mecanum motor powers
            double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1.0);
            double frontLeftPower = ((rotY + rotX + rx) / denominator) * DRIVE_SCALE_FL;
            double backLeftPower = ((rotY - rotX + rx) / denominator) * DRIVE_SCALE_BL;
            double frontRightPower = ((rotY - rotX - rx) / denominator) * DRIVE_SCALE_FR;
            double backRightPower = ((rotY + rotX - rx) / denominator) * DRIVE_SCALE_BR;

            // Short reverse pulse when the sticks are released, to cancel momentum
            boolean hasInput = Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx) > 0.01;
            if (hasInput) {
                wasMoving = true;
                braking = false;
                lastPowers[0] = frontLeftPower;
                lastPowers[1] = backLeftPower;
                lastPowers[2] = frontRightPower;
                lastPowers[3] = backRightPower;
            } else {
                if (wasMoving) {
                    wasMoving = false;
                    braking = true;
                    brakeTimer.reset();
                }
                double speed = Math.hypot(pinpoint.getVelX(DistanceUnit.INCH), pinpoint.getVelY(DistanceUnit.INCH));
                if (braking && (brakeTimer.seconds() >= BRAKE_PULSE_SEC || speed < BRAKE_STOPPED_IN_PER_SEC)) {
                    braking = false;
                }
                if (braking) {
                    frontLeftPower = brakePower(lastPowers[0]);
                    backLeftPower = brakePower(lastPowers[1]);
                    frontRightPower = brakePower(lastPowers[2]);
                    backRightPower = brakePower(lastPowers[3]);
                }
            }

            frontLeftMotor.setPower(frontLeftPower);
            backLeftMotor.setPower(backLeftPower);
            frontRightMotor.setPower(frontRightPower);
            backRightMotor.setPower(backRightPower);

            // Flower bar
            boolean bPressed = gamepad1.b;
            if (bPressed && !bWasPressed) {
                flowerBarUp = !flowerBarUp;
            }
            bWasPressed = bPressed;
            flowerBar.setPosition(flowerBarUp ? FLOWER_BAR_UP : FLOWER_BAR_DOWN);

            // Intake: flower bar down runs it automatically; the trigger reverses and overrides everything
            boolean reversing = gamepad1.left_trigger > TRIGGER_THRESHOLD;
            boolean intaking = !reversing && (gamepad1.left_bumper || !flowerBarUp);
            if (reversing) {
                intake.setPower(INTAKE_REVERSE_POWER);
            } else if (intaking) {
                intake.setPower(INTAKE_IN_POWER);
            } else {
                intake.setPower(0);
            }

            // Rumble when a ball has been in range for BALL_SEEN_RUMBLE_SEC while intaking; the intake itself keeps running
            double distanceIn = Double.NaN;
            if (distanceSensor != null) {
                double reading = distanceSensor.getDistance(DistanceUnit.INCH);
                if (!Double.isNaN(reading)) {
                    distanceIn = Range.clip(reading, 0, DISTANCE_MAX_IN);
                }
            }
            boolean ballInRange = !Double.isNaN(distanceIn) && distanceIn < BALL_RANGE_IN;
            if (!(intaking && ballInRange)) {
                ballSeenTimer.reset();
            }
            boolean shouldRumble = ballSeenTimer.seconds() >= BALL_SEEN_RUMBLE_SEC;
            leds.update(false, 0, false, ballInRange);
            if (shouldRumble && !rumbling) {
                gamepad1.rumble(1.0, 1.0, Gamepad.RUMBLE_DURATION_CONTINUOUS);
                rumbling = true;
            } else if (!shouldRumble && rumbling) {
                gamepad1.stopRumble();
                rumbling = false;
            }

            // Aim point: live Pedro-frame pose from odometry, flips once the robot crosses AIM_FLIP_Y
            double startHeadingRad = Math.toRadians(START_HEADING_PEDRO_DEG);
            double odoX = pinpoint.getPosX(DistanceUnit.INCH);
            double odoY = pinpoint.getPosY(DistanceUnit.INCH);
            double pedroX = START_X_PEDRO + odoX * Math.cos(startHeadingRad) - odoY * Math.sin(startHeadingRad);
            double pedroY = START_Y_PEDRO + odoX * Math.sin(startHeadingRad) + odoY * Math.cos(startHeadingRad);
            double pedroHeadingDeg = START_HEADING_PEDRO_DEG + pinpoint.getHeading(AngleUnit.DEGREES);
            double[] aimPoint = aimPointForY(pedroY); // {x, y}; hand this to the aiming code

            // Telemetry
            telemetry.addData("Pedro pose", "x %.1f, y %.1f, heading %.1f", pedroX, pedroY, pedroHeadingDeg);
            telemetry.addData("Aim point", "x %.0f, y %.0f (%s)", aimPoint[0], aimPoint[1], pedroY > AIM_FLIP_Y ? "before flip" : "after flip");
            telemetry.addData("Drive mode (Back to toggle)", fieldCentric ? "FIELD-CENTRIC" : "ROBOT-RELATIVE");
            telemetry.addData("Drive speed", "%s | translate %.2f, turn %.2f", gamepad1.a ? "SLUG" : "normal", translateSpeed, DRIVE_SPEED);
            telemetry.addData("Heading", "%.2f degrees", imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
            telemetry.addData("Pinpoint X", "%.2f", pinpoint.getPosX(DistanceUnit.INCH));
            telemetry.addData("Pinpoint Y", "%.2f", pinpoint.getPosY(DistanceUnit.INCH));
            telemetry.addData("FL Power", "%.2f", frontLeftPower);
            telemetry.addData("BL Power", "%.2f", backLeftPower);
            telemetry.addData("FR Power", "%.2f", frontRightPower);
            telemetry.addData("BR Power", "%.2f", backRightPower);
            telemetry.addData("Intake", reversing ? "REVERSE" : intaking ? "IN" : "OFF");
            telemetry.addData("Flower bar", flowerBarUp ? "UP" : "DOWN");
            telemetry.addData("Intake distance", distanceSensor == null ? "not configured" : String.format("%.1f in%s", distanceIn, ballInRange ? " (ball)" : ""));
            telemetry.update();
        }

        gamepad1.stopRumble();
    }

    /** Aim point {x, y} in Pedro coordinates for the robot's current Pedro y. */
    private static double[] aimPointForY(double pedroY) {
        return new double[] {AIM_X, pedroY > AIM_FLIP_Y ? AIM_Y_BEFORE_FLIP : AIM_Y_AFTER_FLIP};
    }

    /** How much a command speeds up in the new direction; slowing down toward zero counts as 0, a reversal counts the full swing. */
    private static double accelerationJump(double applied, double target) {
        if (applied * target >= 0) {
            return Math.max(0.0, Math.abs(target) - Math.abs(applied));
        }
        return Math.abs(target - applied);
    }

    /** Fraction of target after elapsedSec: 1 - 0.5^(n+1) for equal-length step n, then 1.0 once the ramp time is up. */
    private static double harmonicRamp(double elapsedSec) {
        if (elapsedSec >= HARMONIC_RAMP_TIME_SEC) {
            return 1.0;
        }
        int step = (int) (elapsedSec / (HARMONIC_RAMP_TIME_SEC / HARMONIC_RAMP_STEPS));
        return 1.0 - Math.pow(0.5, step + 1);
    }

    /** Opposite-direction pulse for one wheel, never stronger than the power it was running at. */
    private static double brakePower(double lastPower) {
        return -Math.signum(lastPower) * Math.min(BRAKE_PULSE_POWER, Math.abs(lastPower));
    }
}

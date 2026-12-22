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

    // ---- Turret auto-aim ----
    static final String TURRET1_NAME = "turret1";
    static final String TURRET2_NAME = "turret2";
    // Pod offsets from the robot's tracking point, in inches. X pod: +left. Y pod: +forward.
    static final double FORWARD_POD_Y = 7.324556;
    static final double STRAFE_POD_X = 0;
    // Axon Max in servo mode: ~355 deg for the full 0..1 range. TUNE these to the real build:
    // TURRET_SERVO_PER_TURRET = servo degrees per turret degree (servo-to-turret gearing; 1 = direct drive)
    static final double SERVO_RANGE_DEG = 355;
    static final double TURRET_SERVO_PER_TURRET = 1.0;
    // Servo position (0..1) when the turret is at its zero angle (pointing left). Travel from zero is negative,
    // so zero sits at 1.0 and the turret sweeps toward 0. If it sweeps the wrong way, set this to 0.0 and
    // TURRET_SERVO_SIGN to -1.
    static final double TURRET_SERVO_POS_AT_ZERO = 1.0;
    static final double TURRET_SERVO_SIGN = 1;
    // Reverse a servo that is mounted mirrored so both push the turret the same way
    static final boolean REVERSE_TURRET1 = false;
    static final boolean REVERSE_TURRET2 = false;
    // The turret starts at its zero angle: the robot's LEFT, +90 deg from the front. It sweeps 270 deg
    // clockwise from there (left -> front -> right -> back), so the left-rear quadrant is unreachable.
    static final double TURRET_ZERO_ANGLE_DEG = 90;
    static final double TURRET_MIN_ANGLE_DEG = -270;
    static final double TURRET_MAX_ANGLE_DEG = 0;
    static final double TURRET_LIMIT_MARGIN_DEG = 3;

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
                DcMotor intake2 = hardwareMap.get(DcMotor.class, "intake2");
        Servo flowerBar = hardwareMap.get(Servo.class, "flowerBar");

        // Pinpoint
        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(FORWARD_POD_Y, STRAFE_POD_X, DistanceUnit.INCH);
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
        intake2.setDirection(DcMotor.Direction.FORWARD);
        flowerBar.setDirection(Servo.Direction.REVERSE);

        // Motor modes
        frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Brake when there is no drive input so the robot doesn't coast
        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Intake distance sensor (optional)
        DistanceSensor distanceSensor = hardwareMap.tryGet(DistanceSensor.class, DISTANCE_SENSOR_NAME);

        // Turret servos (servo mode); the turret must start at its zero angle (pointing left)
        Servo turret1 = hardwareMap.get(Servo.class, TURRET1_NAME);
        Servo turret2 = hardwareMap.get(Servo.class, TURRET2_NAME);
        turret1.setDirection(REVERSE_TURRET1 ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        turret2.setDirection(REVERSE_TURRET2 ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        turret1.setPosition(TURRET_SERVO_POS_AT_ZERO);
        turret2.setPosition(TURRET_SERVO_POS_AT_ZERO);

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
            double intakePower = reversing ? INTAKE_REVERSE_POWER : intaking ? INTAKE_IN_POWER : 0;
            intake.setPower(intakePower);
            intake2.setPower(intakePower);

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
            double[] aimPoint = aimPointForY(pedroY); // {x, y}; the turret tracks this

            // Turret: point at the aim point. Angle relative to the robot's front, wrapped to [-pi, pi]
            double angleToAim = Math.atan2(aimPoint[1] - pedroY, aimPoint[0] - pedroX);
            double relative = angleToAim - Math.toRadians(pedroHeadingDeg);
            relative = Math.atan2(Math.sin(relative), Math.cos(relative));

            // Encoder angle from the zero position, wrapped into [MIN, MIN + 360)
            double desiredDeg = Math.toDegrees(relative) - TURRET_ZERO_ANGLE_DEG - TURRET_MIN_ANGLE_DEG;
            desiredDeg = TURRET_MIN_ANGLE_DEG + desiredDeg - 360 * Math.floor(desiredDeg / 360);

            // Targets in the unreachable gap go to the nearest end of travel, then stay a little inside the limits
            double targetDeg = desiredDeg;
            if (desiredDeg > TURRET_MAX_ANGLE_DEG) {
                double gapMid = (TURRET_MAX_ANGLE_DEG + TURRET_MIN_ANGLE_DEG + 360) / 2;
                targetDeg = desiredDeg > gapMid ? TURRET_MIN_ANGLE_DEG : TURRET_MAX_ANGLE_DEG;
            }
            targetDeg = Math.max(TURRET_MIN_ANGLE_DEG + TURRET_LIMIT_MARGIN_DEG,
                    Math.min(TURRET_MAX_ANGLE_DEG - TURRET_LIMIT_MARGIN_DEG, targetDeg));

            double servoPos = Range.clip(TURRET_SERVO_POS_AT_ZERO
                    + TURRET_SERVO_SIGN * targetDeg * TURRET_SERVO_PER_TURRET / SERVO_RANGE_DEG, 0.0, 1.0);
            turret1.setPosition(servoPos);
            turret2.setPosition(servoPos);

            // Telemetry
            telemetry.addData("Pedro pose", "x %.1f, y %.1f, heading %.1f", pedroX, pedroY, pedroHeadingDeg);
            telemetry.addData("Aim point", "x %.0f, y %.0f (%s)", aimPoint[0], aimPoint[1], pedroY > AIM_FLIP_Y ? "before flip" : "after flip");
            telemetry.addData("Turret", "target %.1f deg, servo %.3f", targetDeg, servoPos);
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

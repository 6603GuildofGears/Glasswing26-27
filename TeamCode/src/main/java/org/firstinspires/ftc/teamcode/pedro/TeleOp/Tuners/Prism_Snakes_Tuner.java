package org.firstinspires.ftc.teamcode.pedro.TeleOp.Tuners;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.Direction;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver.Artboard;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver.LayerHeight;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;

/*
 * Tuner for a "ball of LEDs runs down the strip" animation on the goBILDA Prism (hardware config name: "prism").
 * The Prism renders the animation itself; this OpMode only sends its settings. Each snake cycles through the
 * colors of the selected preset. Changes show up live.
 *
 *   Back                = cycle presets (Cool: blue/teal/green/indigo/purple/pink, Fire: red -> yellow -> red)
 *   Dpad up / down      = speed +/- 0.05 (0 to 1)
 *   Dpad right / left   = snake length +/- 1 LED
 *   Right / left bumper = spacing between snakes +/- 1 LED
 *   B                   = reverse direction
 *   A / X               = brightness +10 % / -10 %
 *   Y                   = save to Artboard 0 and enable it as the boot animation
 */
@com.qualcomm.robotcore.eventloop.opmode.Disabled
@TeleOp(name = "Prism Snakes Tuner", group = "Tuning")
public class Prism_Snakes_Tuner extends LinearOpMode {

    static final String PRISM_NAME = "prism";

    static final Color[] COOL_PALETTE = {
            new Color(0, 98, 255),    // blue
            new Color(0, 255, 174),   // teal
            new Color(0, 255, 60),    // green
            new Color(60, 0, 255),    // indigo
            new Color(162, 0, 255),   // purple
            new Color(255, 125, 177), // pink
    };

    // Red up to yellow and back down; the last color blends into the first, so the loop returns to red
    static final Color[] FIRE_PALETTE = {
            new Color(255, 0, 0),
            new Color(255, 85, 0),
            new Color(255, 170, 0),
            new Color(255, 255, 0),
            new Color(255, 170, 0),
            new Color(255, 85, 0),
    };

    static final String[] PRESET_NAMES = {"Cool", "Fire"};
    static final Color[][] PRESETS = {COOL_PALETTE, FIRE_PALETTE};

    static final float START_SPEED = 0.5f;
    static final float SPEED_STEP = 0.05f;
    static final int START_BRIGHTNESS = 100;
    static final int BRIGHTNESS_STEP = 10;
    static final int START_LENGTH = 5;
    static final int START_SPACING = 2;
    static final int MAX_LEDS = 255;

    @Override
    public void runOpMode() {
        GoBildaPrismDriver prism = hardwareMap.get(GoBildaPrismDriver.class, PRISM_NAME);

        float speed = START_SPEED;
        int length = START_LENGTH;
        int spacing = START_SPACING;
        int brightness = START_BRIGHTNESS;
        int preset = 0;
        boolean backward = true; // the Prism's default direction

        PrismAnimations.Snakes snakes = new PrismAnimations.Snakes(length, spacing, length + spacing,
                Color.TRANSPARENT, speed, Direction.Backward, PRESETS[preset]);
        snakes.setBrightness(brightness);

        prism.clearAllAnimations();
        prism.insertAndUpdateAnimation(LayerHeight.LAYER_0, snakes);

        String status = "";
        telemetry.addLine("Press START");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            boolean changed = false;
            if (gamepad1.dpadUpWasPressed()) { speed = Range.clip(speed + SPEED_STEP, 0f, 1f); changed = true; }
            if (gamepad1.dpadDownWasPressed()) { speed = Range.clip(speed - SPEED_STEP, 0f, 1f); changed = true; }
            if (gamepad1.dpadRightWasPressed()) { length = Math.min(length + 1, MAX_LEDS); changed = true; }
            if (gamepad1.dpadLeftWasPressed()) { length = Math.max(length - 1, 1); changed = true; }
            if (gamepad1.rightBumperWasPressed()) { spacing = Math.min(spacing + 1, MAX_LEDS); changed = true; }
            if (gamepad1.leftBumperWasPressed()) { spacing = Math.max(spacing - 1, 0); changed = true; }
            if (gamepad1.bWasPressed()) { backward = !backward; changed = true; }
            if (gamepad1.aWasPressed()) { brightness = Math.min(brightness + BRIGHTNESS_STEP, 100); changed = true; }
            if (gamepad1.xWasPressed()) { brightness = Math.max(brightness - BRIGHTNESS_STEP, 0); changed = true; }
            if (gamepad1.backWasPressed()) { preset = (preset + 1) % PRESETS.length; changed = true; }

            if (changed) {
                snakes.setColors(PRESETS[preset]);
                snakes.setBrightness(brightness);
                snakes.setSpeed(speed);
                snakes.setSnakeLength(length);
                snakes.setSpacingBetween(spacing);
                snakes.setRepeatAfter(length + spacing); // pattern repeats once per snake + gap
                snakes.setDirection(backward ? Direction.Backward : Direction.Forward);
                prism.updateAnimationFromIndex(LayerHeight.LAYER_0);
                status = "";
            }

            if (gamepad1.yWasPressed()) {
                prism.saveCurrentAnimationsToArtboard(Artboard.ARTBOARD_0);
                prism.enableDefaultBootArtboard(true);
                status = "Saved to Artboard 0, boot animation enabled";
            }

            telemetry.addData("Preset", "%s (Back cycles)", PRESET_NAMES[preset]);
            telemetry.addData("Speed", "%.2f (dpad up/down)", speed);
            telemetry.addData("Snake length", "%d (dpad right/left)", length);
            telemetry.addData("Spacing", "%d (bumpers)", spacing);
            telemetry.addData("Direction", backward ? "Backward (B toggles)" : "Forward (B toggles)");
            telemetry.addData("Brightness", "%d%% (A up / X down)", brightness);
            telemetry.addData("LEDs", prism.getNumberOfLEDs());
            telemetry.addLine("Y = save to Artboard 0 as the boot animation");
            if (!status.isEmpty()) telemetry.addLine(status);
            telemetry.update();
            sleep(20);
        }
    }
}

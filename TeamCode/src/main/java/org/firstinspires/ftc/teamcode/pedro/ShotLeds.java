package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.Direction;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver.Artboard;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver.LayerHeight;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;

/**
 * Drives the Prism LEDs for the shooter and the intake, shared by the Slug TeleOp and the autos. Call update() every loop.
 * Priority, highest first:
 *   1. Spinning up for a shot: red snake that speeds up as the flywheel nears its target rpm
 *   2. Feed start: solid red, off, solid red, off (two blinks), then solid red held for RED_HOLD_SEC, then back to normal
 *   3. Ball held (sensor in range for the ballHeldSec constructor arg): green on, off, on, off, then solid green
 *   4. Otherwise the saved default animation (Artboard 0)
 * Every state change is one short I2C write; nothing is sent while the state stays the same.
 */
public class ShotLeds {
    static final int SNAKE_LENGTH = 5;
    static final int SNAKE_SPACING = 10;
    static final float SNAKE_MIN_SPEED = 0.1f;  // flywheel just starting
    static final float SNAKE_MAX_SPEED = 1.0f;  // flywheel at target
    static final float SNAKE_SPEED_STEP = 0.05f; // only resend the speed when it moves by this much

    static final double RED_STEP_SEC = 0.15;    // length of each red / off step in the two blinks
    static final double RED_HOLD_SEC = 2;     // the final solid red stays on this long

    static final double LED_FULL_SEC = 0.5;     // default ball-held threshold (callers can pass their own)
    static final double GREEN_STEP_SEC = 0.15;  // length of each on / off step: on, off, on, off, then solid

    private enum Look { DEFAULT, SNAKE, GREEN, RED, OFF }

    private final GoBildaPrismDriver prism;
    private final double ballHeldSec;
    private final PrismAnimations.Snakes snakes = new PrismAnimations.Snakes(
            SNAKE_LENGTH, SNAKE_SPACING, SNAKE_LENGTH + SNAKE_SPACING, Color.TRANSPARENT, SNAKE_MIN_SPEED,
            Direction.Backward, Color.RED);
    private final PrismAnimations.Solid red = new PrismAnimations.Solid(Color.RED);
    private final PrismAnimations.Solid green = new PrismAnimations.Solid(Color.GREEN);
    private final ElapsedTime flashTimer = new ElapsedTime();
    private final ElapsedTime ballTimer = new ElapsedTime();

    private Look shown = Look.DEFAULT;
    private float shownSnakeSpeed = SNAKE_MIN_SPEED;
    private boolean flashing;
    private boolean wasFeeding;

    /** prism may be null (not in the hardware config); everything then does nothing. */
    public ShotLeds(GoBildaPrismDriver prism) {
        this(prism, LED_FULL_SEC);
    }

    /** ballHeldSec: how long the sensor must see a ball before the green sequence starts. */
    public ShotLeds(GoBildaPrismDriver prism, double ballHeldSec) {
        this.prism = prism;
        this.ballHeldSec = ballHeldSec;
    }

    /**
     * @param spinningUp    a shot is spinning up (before the feed starts)
     * @param spinProgress  flywheel rpm / target rpm
     * @param feeding       the shot is feeding
     * @param ballInRange   the intake distance sensor currently sees a ball
     */
    public void update(boolean spinningUp, double spinProgress, boolean feeding, boolean ballInRange) {
        if (prism == null) return;

        if (feeding && !wasFeeding) {
            flashing = true;
            flashTimer.reset();
        }
        wasFeeding = feeding;
        if (!ballInRange) ballTimer.reset();

        Look look;
        float snakeSpeed = shownSnakeSpeed;
        if (spinningUp) {
            flashing = false;
            look = Look.SNAKE;
            snakeSpeed = SNAKE_MIN_SPEED + (SNAKE_MAX_SPEED - SNAKE_MIN_SPEED) * (float) Range.clip(spinProgress, 0, 1);
        } else if (flashing && flashTimer.seconds() < 4 * RED_STEP_SEC + RED_HOLD_SEC) {
            // red, off, red, off (two blinks), then solid red for RED_HOLD_SEC
            int step = (int) (flashTimer.seconds() / RED_STEP_SEC);
            look = (step < 4 && step % 2 == 1) ? Look.OFF : Look.RED;
        } else {
            flashing = false;
            look = Look.DEFAULT;
            if (ballInRange && ballTimer.seconds() >= ballHeldSec) {
                int step = (int) ((ballTimer.seconds() - ballHeldSec) / GREEN_STEP_SEC);
                look = (step < 4 && step % 2 == 1) ? Look.OFF : Look.GREEN;
            }
        }

        if (look != shown) {
            switch (look) {
                case DEFAULT:
                    prism.loadAnimationsFromArtboard(Artboard.ARTBOARD_0);
                    break;
                case SNAKE:
                    snakes.setSpeed(snakeSpeed);
                    shownSnakeSpeed = snakeSpeed;
                    prism.clearAllAnimations();
                    prism.insertAndUpdateAnimation(LayerHeight.LAYER_0, snakes);
                    break;
                case GREEN:
                    prism.clearAllAnimations();
                    prism.insertAndUpdateAnimation(LayerHeight.LAYER_0, green);
                    break;
                case RED:
                    prism.clearAllAnimations();
                    prism.insertAndUpdateAnimation(LayerHeight.LAYER_0, red);
                    break;
                case OFF:
                    prism.clearAllAnimations();
                    break;
            }
            shown = look;
        } else if (look == Look.SNAKE && Math.abs(snakeSpeed - shownSnakeSpeed) >= SNAKE_SPEED_STEP) {
            snakes.setSpeed(snakeSpeed);
            shownSnakeSpeed = snakeSpeed;
            prism.updateAnimationFromIndex(LayerHeight.LAYER_0);
        }
    }

    public String getLook() {
        return shown.name();
    }
}

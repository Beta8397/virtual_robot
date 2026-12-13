package com.qualcomm.hardware.rev;

import com.qualcomm.robotcore.hardware.HardwareDevice;

import java.util.Objects;

/**
 * Simulated REV Blinkin LED Driver.
 *
 * <p>Matches the FTC SDK's {@code RevBlinkinLedDriver}: the same {@link BlinkinPattern} names in
 * the same order, and the same {@link #setPattern} call, so robot code that drives a Blinkin
 * compiles and runs unchanged. Get it from the hardware map the usual way:
 * {@code hardwareMap.get(RevBlinkinLedDriver.class, "leds")}.
 *
 * <p>On a real robot, the Blinkin shows whatever pattern the code last sent. When no OpMode is
 * running, the hub sends no signal and the Blinkin plays its own default pattern, which is stored on
 * the device. Here, {@link #getPattern()} returns {@code null} in that "no signal" state.
 * A robot configuration can read {@link #getPattern()} to draw the LEDs.
 */
public class RevBlinkinLedDriver implements HardwareDevice {

    /**
     * Blinkin patterns, in the order of the Blinkin's pattern table. The order matters: on a real
     * robot, the pattern's position in this list sets the signal sent to the Blinkin.
     */
    public enum BlinkinPattern {
        RAINBOW_RAINBOW_PALETTE,
        RAINBOW_PARTY_PALETTE,
        RAINBOW_OCEAN_PALETTE,
        RAINBOW_LAVA_PALETTE,
        RAINBOW_FOREST_PALETTE,
        RAINBOW_WITH_GLITTER,
        CONFETTI,
        SHOT_RED,
        SHOT_BLUE,
        SHOT_WHITE,
        SINELON_RAINBOW_PALETTE,
        SINELON_PARTY_PALETTE,
        SINELON_OCEAN_PALETTE,
        SINELON_LAVA_PALETTE,
        SINELON_FOREST_PALETTE,
        BEATS_PER_MINUTE_RAINBOW_PALETTE,
        BEATS_PER_MINUTE_PARTY_PALETTE,
        BEATS_PER_MINUTE_OCEAN_PALETTE,
        BEATS_PER_MINUTE_LAVA_PALETTE,
        BEATS_PER_MINUTE_FOREST_PALETTE,
        FIRE_MEDIUM,
        FIRE_LARGE,
        TWINKLES_RAINBOW_PALETTE,
        TWINKLES_PARTY_PALETTE,
        TWINKLES_OCEAN_PALETTE,
        TWINKLES_LAVA_PALETTE,
        TWINKLES_FOREST_PALETTE,
        COLOR_WAVES_RAINBOW_PALETTE,
        COLOR_WAVES_PARTY_PALETTE,
        COLOR_WAVES_OCEAN_PALETTE,
        COLOR_WAVES_LAVA_PALETTE,
        COLOR_WAVES_FOREST_PALETTE,
        LARSON_SCANNER_RED,
        LARSON_SCANNER_GRAY,
        LIGHT_CHASE_RED,
        LIGHT_CHASE_BLUE,
        LIGHT_CHASE_GRAY,
        HEARTBEAT_RED,
        HEARTBEAT_BLUE,
        HEARTBEAT_WHITE,
        HEARTBEAT_GRAY,
        BREATH_RED,
        BREATH_BLUE,
        BREATH_GRAY,
        STROBE_RED,
        STROBE_BLUE,
        STROBE_GOLD,
        STROBE_WHITE,
        CP1_END_TO_END_BLEND_TO_BLACK,
        CP1_LARSON_SCANNER,
        CP1_LIGHT_CHASE,
        CP1_HEARTBEAT_SLOW,
        CP1_HEARTBEAT_MEDIUM,
        CP1_HEARTBEAT_FAST,
        CP1_BREATH_SLOW,
        CP1_BREATH_FAST,
        CP1_SHOT,
        CP1_STROBE,
        CP2_END_TO_END_BLEND_TO_BLACK,
        CP2_LARSON_SCANNER,
        CP2_LIGHT_CHASE,
        CP2_HEARTBEAT_SLOW,
        CP2_HEARTBEAT_MEDIUM,
        CP2_HEARTBEAT_FAST,
        CP2_BREATH_SLOW,
        CP2_BREATH_FAST,
        CP2_SHOT,
        CP2_STROBE,
        CP1_2_SPARKLE_1_ON_2,
        CP1_2_SPARKLE_2_ON_1,
        CP1_2_COLOR_GRADIENT,
        CP1_2_BEATS_PER_MINUTE,
        CP1_2_END_TO_END_BLEND_1_TO_2,
        CP1_2_END_TO_END_BLEND,
        CP1_2_NO_BLENDING,
        CP1_2_TWINKLES,
        CP1_2_COLOR_WAVES,
        CP1_2_SINELON,
        HOT_PINK,
        DARK_RED,
        RED,
        RED_ORANGE,
        ORANGE,
        GOLD,
        YELLOW,
        LAWN_GREEN,
        LIME,
        DARK_GREEN,
        GREEN,
        BLUE_GREEN,
        AQUA,
        SKY_BLUE,
        DARK_BLUE,
        BLUE,
        BLUE_VIOLET,
        VIOLET,
        WHITE,
        GRAY,
        DARK_GRAY,
        BLACK;

        private static final BlinkinPattern[] elements = values();

        /** The pattern at this position in the table, wrapping around past the end. */
        public static BlinkinPattern fromNumber(int number) {
            return elements[number % elements.length];
        }

        /** The next pattern in the table, wrapping from the last back to the first. */
        public BlinkinPattern next() {
            return elements[(ordinal() + 1) % elements.length];
        }

        /** The previous pattern in the table, wrapping from the first to the last. */
        public BlinkinPattern previous() {
            return elements[(ordinal() - 1 + elements.length) % elements.length];
        }
    }

    private BlinkinPattern pattern = null;

    /** Shows this pattern until another one is set or the OpMode ends. */
    public synchronized void setPattern(BlinkinPattern pattern) {
        this.pattern = Objects.requireNonNull(pattern, "pattern");
    }

    /**
     * Simulator only: the pattern the robot code last set, or {@code null} if it hasn't set one
     * since the OpMode started. {@code null} means the real Blinkin would be playing its stored
     * default pattern.
     */
    public synchronized BlinkinPattern getPattern() {
        return pattern;
    }

    @Override
    public Manufacturer getManufacturer() {
        return Manufacturer.Lynx;
    }

    @Override
    public String getDeviceName() {
        return "REV Blinkin LED Driver";
    }

    /** Back to "no signal" between OpModes, as on a real robot. */
    @Override
    public synchronized void resetDeviceConfigurationForOpMode() {
        pattern = null;
    }

    @Override
    public synchronized void close() {
        pattern = null;
    }
}

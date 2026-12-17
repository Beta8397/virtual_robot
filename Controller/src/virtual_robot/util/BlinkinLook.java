package virtual_robot.util;

import com.qualcomm.hardware.rev.RevBlinkinLedDriver.BlinkinPattern;
import javafx.scene.paint.Color;

import java.util.Map;

/**
 * What a REV Blinkin pattern looks like: the color of every LED on a strip at a moment in time.
 *
 * <p>An approximation for the simulator, not a copy of the Blinkin's firmware. Each pattern gets the
 * right colors and the right kind of movement (chase, scanner, breath, waves, sparkle...), so you can
 * tell at a glance which pattern your code chose. Speeds are close, not exact.
 *
 * <p>Pure function of its inputs, so it's easy to test and the same time always gives the same frame.
 */
public final class BlinkinLook {
    private BlinkinLook() {}

    private static final Color OFF = Color.BLACK;

    /** The fixed colors in pattern names: LIGHT_CHASE_RED, STROBE_GOLD, ... */
    private static final Map<String, Color> NAMED = Map.ofEntries(
            Map.entry("RED", Color.web("#ff0000")), Map.entry("BLUE", Color.web("#0040ff")),
            Map.entry("WHITE", Color.web("#ffffff")), Map.entry("GRAY", Color.web("#808080")),
            Map.entry("GOLD", Color.web("#ffb000")));

    /** The solid colors at the end of the pattern table. */
    private static final Map<String, Color> SOLID = Map.ofEntries(
            Map.entry("HOT_PINK", Color.web("#ff1493")), Map.entry("DARK_RED", Color.web("#8b0000")),
            Map.entry("RED", Color.web("#ff0000")), Map.entry("RED_ORANGE", Color.web("#ff4500")),
            Map.entry("ORANGE", Color.web("#ff8000")), Map.entry("GOLD", Color.web("#ffb000")),
            Map.entry("YELLOW", Color.web("#ffff00")), Map.entry("LAWN_GREEN", Color.web("#7cfc00")),
            Map.entry("LIME", Color.web("#32cd32")), Map.entry("DARK_GREEN", Color.web("#006400")),
            Map.entry("GREEN", Color.web("#00ff00")), Map.entry("BLUE_GREEN", Color.web("#0d98ba")),
            Map.entry("AQUA", Color.web("#00ffff")), Map.entry("SKY_BLUE", Color.web("#87ceeb")),
            Map.entry("DARK_BLUE", Color.web("#00008b")), Map.entry("BLUE", Color.web("#0000ff")),
            Map.entry("BLUE_VIOLET", Color.web("#8a2be2")), Map.entry("VIOLET", Color.web("#ee82ee")),
            Map.entry("WHITE", Color.web("#ffffff")), Map.entry("GRAY", Color.web("#808080")),
            Map.entry("DARK_GRAY", Color.web("#404040")), Map.entry("BLACK", Color.BLACK));

    /** The Blinkin's built-in palettes. */
    private static final Map<String, Color[]> PALETTES = Map.of(
            "RAINBOW", colors("#ff0000", "#ff8000", "#ffff00", "#00ff00", "#0080ff", "#8000ff"),
            "PARTY", colors("#5500ab", "#84007c", "#b5004b", "#e5001b", "#e81700", "#b84700", "#ab7700", "#ab5500"),
            "OCEAN", colors("#191970", "#00008b", "#000080", "#0000cd", "#008b8b", "#0080c0", "#00ffff", "#40e0d0"),
            "LAVA", colors("#000000", "#800000", "#ff0000", "#ff4500", "#ff8c00", "#ffff00", "#ff4500", "#800000"),
            "FOREST", colors("#006400", "#228b22", "#556b2f", "#008000", "#2e8b57", "#6b8e23", "#32cd32", "#9acd32"));

    /**
     * Colors for a strip of {@code count} LEDs.
     *
     * @param pattern what the code set, or null for "no signal" (the caller passes the idle pattern instead)
     * @param color1  the Blinkin's Color 1 (CP1 patterns)
     * @param color2  the Blinkin's Color 2 (CP2 patterns)
     * @param seconds time since the strip started, for movement
     */
    public static Color[] frame(BlinkinPattern pattern, Color color1, Color color2, double seconds, int count) {
        Color[] out = new Color[count];
        String name = pattern.name();

        if (SOLID.containsKey(name)) return fill(out, SOLID.get(name));

        if (name.startsWith("CP1_2_")) return twoColor(name.substring(6), color1, color2, seconds, out);
        if (name.startsWith("CP1_")) return oneColor(name.substring(4), color1, seconds, out);
        if (name.startsWith("CP2_")) return oneColor(name.substring(4), color2, seconds, out);

        // Fixed color + effect: LIGHT_CHASE_RED, HEARTBEAT_WHITE, SHOT_BLUE ...
        int cut = name.lastIndexOf('_');
        String last = name.substring(cut + 1);
        if (NAMED.containsKey(last)) {
            String effect = name.substring(0, cut);
            return oneColor(effect.equals("BREATH") || effect.equals("HEARTBEAT") ? effect + "_MEDIUM" : effect,
                    NAMED.get(last), seconds, out);
        }

        // Palette patterns: RAINBOW_OCEAN_PALETTE, TWINKLES_LAVA_PALETTE, FIRE_LARGE, CONFETTI ...
        if (name.equals("CONFETTI")) return twinkles(PALETTES.get("PARTY"), seconds, out, 8);
        if (name.equals("RAINBOW_WITH_GLITTER")) return glitter(waves(PALETTES.get("RAINBOW"), seconds, out, 0.5), seconds);
        if (name.startsWith("FIRE_")) return fire(seconds, out, name.endsWith("LARGE"));
        Color[] palette = PALETTES.get(name.replaceAll("^.*?_?(RAINBOW|PARTY|OCEAN|LAVA|FOREST)_PALETTE$", "$1"));
        if (palette == null) return fill(out, Color.MAGENTA);   // unknown: obviously wrong, never silently blank
        if (name.startsWith("RAINBOW_")) return waves(palette, seconds, out, 0.5);
        if (name.startsWith("COLOR_WAVES_")) return waves(palette, seconds, out, 0.15);
        if (name.startsWith("SINELON_")) return sinelon(palette, OFF, seconds, out);
        if (name.startsWith("BEATS_PER_MINUTE_")) return pulse(waves(palette, seconds, out, 0.3), seconds, 0.5);
        if (name.startsWith("TWINKLES_")) return twinkles(palette, seconds, out, 3);
        return fill(out, Color.MAGENTA);
    }

    // ---- effects -------------------------------------------------------------------------------

    private static Color[] oneColor(String effect, Color c, double t, Color[] out) {
        int n = out.length;
        switch (effect) {
            case "LIGHT_CHASE" -> {                       // every third LED lit, marching along
                int shift = (int) Math.floor(t * 12);
                for (int i = 0; i < n; i++) out[i] = Math.floorMod(i - shift, 3) == 0 ? c : dim(c, 0.08);
            }
            case "LARSON_SCANNER" -> {                     // one bright eye sweeping back and forth
                double eye = bounce(t * 0.8) * (n - 1);
                for (int i = 0; i < n; i++) out[i] = dim(c, Math.max(0.05, 1 - Math.abs(i - eye) / 2.5));
            }
            case "SHOT" -> {                               // a short pulse that runs along the strip
                double head = (t * 1.2 % 1.0) * (n + 4);
                for (int i = 0; i < n; i++) {
                    double d = head - i;
                    out[i] = d >= 0 && d < 4 ? dim(c, 1 - d / 4) : OFF;
                }
            }
            case "STROBE" -> fill(out, (t * 8 % 1.0) < 0.5 ? c : OFF);
            case "BREATH_SLOW" -> fill(out, dim(c, breath(t, 4)));
            case "BREATH_FAST", "BREATH_MEDIUM" -> fill(out, dim(c, breath(t, 2)));
            case "HEARTBEAT_SLOW" -> fill(out, dim(c, heartbeat(t, 1.6)));
            case "HEARTBEAT_MEDIUM" -> fill(out, dim(c, heartbeat(t, 1.1)));
            case "HEARTBEAT_FAST" -> fill(out, dim(c, heartbeat(t, 0.7)));
            case "END_TO_END_BLEND_TO_BLACK" -> {         // color fading into black along the strip, drifting
                for (int i = 0; i < n; i++) out[i] = dim(c, 0.5 + 0.5 * Math.sin(2 * Math.PI * (i / (double) n + t * 0.2)));
            }
            default -> fill(out, Color.MAGENTA);
        }
        return out;
    }

    private static Color[] twoColor(String effect, Color c1, Color c2, double t, Color[] out) {
        int n = out.length;
        switch (effect) {
            case "COLOR_WAVES" -> waves(new Color[]{c1, c2}, t, out, 0.2);
            case "COLOR_GRADIENT" -> { for (int i = 0; i < n; i++) out[i] = c1.interpolate(c2, i / (double) Math.max(1, n - 1)); }
            case "END_TO_END_BLEND_1_TO_2", "END_TO_END_BLEND" -> fill(out, c1.interpolate(c2, breath(t, 3)));
            case "NO_BLENDING" -> { for (int i = 0; i < n; i++) out[i] = i < n / 2 ? c1 : c2; }
            case "BEATS_PER_MINUTE" -> pulse(waves(new Color[]{c1, c2}, t, out, 0.3), t, 0.5);
            case "SINELON" -> sinelon(new Color[]{c1}, dim(c2, 0.35), t, out);
            case "TWINKLES" -> twinkles(new Color[]{c1, c2}, t, out, 3);
            case "SPARKLE_1_ON_2" -> sparkle(c1, c2, t, out);
            case "SPARKLE_2_ON_1" -> sparkle(c2, c1, t, out);
            default -> fill(out, Color.MAGENTA);
        }
        return out;
    }

    /** Colors flowing along the strip; speed in palette lengths per second. */
    private static Color[] waves(Color[] palette, double t, Color[] out, double speed) {
        int n = out.length;
        for (int i = 0; i < n; i++) out[i] = sample(palette, i / (double) n + t * speed);
        return out;
    }

    /** One moving dot with a fading tail, over a background. */
    private static Color[] sinelon(Color[] palette, Color background, double t, Color[] out) {
        int n = out.length;
        double dot = bounce(t * 0.5) * (n - 1);
        Color c = sample(palette, t * 0.1);
        for (int i = 0; i < n; i++) out[i] = background.interpolate(c, Math.max(0, 1 - Math.abs(i - dot) / 3));
        return out;
    }

    /** LEDs lighting up and fading at random-looking (but repeatable) moments. */
    private static Color[] twinkles(Color[] palette, double t, Color[] out, double perSecond) {
        for (int i = 0; i < out.length; i++) {
            double phase = t * perSecond / 4 + hash(i, 0) * 7;
            long slot = (long) Math.floor(phase);
            double glow = Math.sin(Math.PI * (phase - slot));
            Color c = palette[(int) (hash(i, slot) * palette.length) % palette.length];
            out[i] = dim(c, hash(i, slot + 1000) < 0.5 ? glow : 0.05);
        }
        return out;
    }

    private static Color[] sparkle(Color spark, Color base, double t, Color[] out) {
        long slot = (long) Math.floor(t * 10);
        for (int i = 0; i < out.length; i++) out[i] = hash(i, slot) < 0.15 ? spark : base;
        return out;
    }

    private static Color[] glitter(Color[] out, double t) {
        long slot = (long) Math.floor(t * 10);
        for (int i = 0; i < out.length; i++) if (hash(i, slot) < 0.1) out[i] = Color.WHITE;
        return out;
    }

    private static Color[] fire(double t, Color[] out, boolean large) {
        long slot = (long) Math.floor(t * 12);
        Color[] lava = PALETTES.get("LAVA");
        for (int i = 0; i < out.length; i++) {
            double heat = 0.4 + 0.6 * hash(i, slot) * (large ? 1 : 0.8);
            out[i] = sample(new Color[]{lava[1], lava[2], lava[3], lava[4], lava[5]}, heat * 0.8);
        }
        return out;
    }

    private static Color[] pulse(Color[] out, double t, double period) {
        double b = 0.35 + 0.65 * breath(t, period);
        for (int i = 0; i < out.length; i++) out[i] = dim(out[i], b);
        return out;
    }

    // ---- helpers -------------------------------------------------------------------------------

    private static Color[] fill(Color[] out, Color c) {
        java.util.Arrays.fill(out, c);
        return out;
    }

    /** A smooth loop through the palette; position 0..1 goes once round (wraps). */
    private static Color sample(Color[] palette, double position) {
        double p = (position % 1.0 + 1.0) % 1.0 * palette.length;
        int a = (int) Math.floor(p) % palette.length;
        return palette[a].interpolate(palette[(a + 1) % palette.length], p - Math.floor(p));
    }

    private static Color dim(Color c, double brightness) {
        double b = Math.max(0, Math.min(1, brightness));
        return Color.color(c.getRed() * b, c.getGreen() * b, c.getBlue() * b);
    }

    /** 0 → 1 → 0 smoothly, once per period. */
    private static double breath(double t, double period) {
        return 0.5 - 0.5 * Math.cos(2 * Math.PI * t / period);
    }

    /** Two quick beats, then a rest. */
    private static double heartbeat(double t, double period) {
        double p = t / period % 1.0;
        double beat1 = Math.exp(-Math.pow((p - 0.10) / 0.05, 2));
        double beat2 = Math.exp(-Math.pow((p - 0.30) / 0.05, 2));
        return Math.max(0.08, Math.max(beat1, 0.7 * beat2));
    }

    /** 0 → 1 → 0 linearly, once per unit. */
    private static double bounce(double x) {
        double p = (x % 2.0 + 2.0) % 2.0;
        return p <= 1 ? p : 2 - p;
    }

    /** A repeatable "random" number in [0, 1) for one LED in one time slot. */
    private static double hash(int led, long slot) {
        long h = led * 0x9E3779B97F4A7C15L + slot * 0xC2B2AE3D27D4EB4FL;
        h ^= h >>> 33; h *= 0xFF51AFD7ED558CCDL; h ^= h >>> 33;
        return (h >>> 11) * 0x1.0p-53;
    }

    private static Color[] colors(String... hex) {
        Color[] c = new Color[hex.length];
        for (int i = 0; i < hex.length; i++) c[i] = Color.web(hex[i]);
        return c;
    }
}

package org.firstinspires.ftc.teamcode.utils;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

public class TelemetryHandler {
    private static Telemetry dsTelemetry;
    private static Telemetry dashTelemetry;
    private static boolean useDashboard = true;

    private static final Map<Integer, List<String>> sections = new TreeMap<>();
    private static final Chain CHAIN = new Chain();

    private TelemetryHandler() {}

    /**
     * Call ONCE at the start of your OpMode.
     * Automatically mirrors telemetry to both Driver Station (with HTML) and FTC Dashboard (clean plain text).
     */
    public static void init(Telemetry telemetry) {
        init(telemetry, true);
    }

    /**
     * Optional overload if you want to toggle FTC Dashboard mirroring on/off.
     */
    public static void init(Telemetry telemetry, boolean enableDashboard) {
        dsTelemetry = telemetry;
        useDashboard = enableDashboard;
        sections.clear();

        if (dsTelemetry != null) {
            dsTelemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);
        }

        if (useDashboard) {
            FtcDashboard dashboard = FtcDashboard.getInstance();
            dashTelemetry = (dashboard != null) ? dashboard.getTelemetry() : null;
        } else {
            dashTelemetry = null;
        }
    }

    // --- Static Entry Points ---

    public static Chain logf(Object... parts) {
        return CHAIN.logfi(0, parts);
    }

    public static Chain logfi(int index, Object... parts) {
        return CHAIN.logfi(index, parts);
    }

    public static Chain logLines(Object... lines) {
        return CHAIN.logLines(0, lines);
    }

    public static Chain logLines(int index, Object... lines) {
        return CHAIN.logLines(index, lines);
    }

    public static Chain log(Object caption) {
        return CHAIN.log(0, caption);
    }

    public static Chain log(Object caption, Object value) {
        return CHAIN.log(0, caption, value);
    }

    public static Chain log(Object caption, Object value, Object unit) {
        return CHAIN.log(0, caption, value, unit);
    }

    public static Chain log(int index, Object caption) {
        return CHAIN.log(index, caption);
    }

    public static Chain log(int index, Object caption, Object value) {
        return CHAIN.log(index, caption, value);
    }

    public static Chain log(int index, Object caption, Object value, Object unit) {
        return CHAIN.log(index, caption, value, unit);
    }

    public static void update() {
        CHAIN.update();
    }

    // --- Chainable Builder ---
    public static class Chain {
        private Chain() {}

        public Chain logf(Object... parts) {
            return logfi(0, parts);
        }

        public Chain logfi(int index, Object... parts) {
            if (parts == null || parts.length == 0) {
                return this;
            }

            String formatted;
            if (parts[0] instanceof String && parts.length > 1 && hasFormatSpecifier((String) parts[0])) {
                String pattern = (String) parts[0];
                Object[] args = new Object[parts.length - 1];
                System.arraycopy(parts, 1, args, 0, args.length);
                formatted = String.format(Locale.US, pattern, args);
            } else {
                StringBuilder sb = new StringBuilder();
                for (Object part : parts) {
                    sb.append(part);
                }
                formatted = sb.toString();
            }

            addEntry(index, formatted);
            return this;
        }

        public Chain logLines(Object... lines) {
            return logLines(0, lines);
        }

        public Chain logLines(int index, Object... lines) {
            for (Object line : lines) {
                addEntry(index, String.valueOf(line));
            }
            return this;
        }

        public Chain log(Object caption) {
            return log(0, caption);
        }

        public Chain log(Object caption, Object value) {
            return log(0, caption, value);
        }

        public Chain log(Object caption, Object value, Object unit) {
            return log(0, caption, value, unit);
        }

        public Chain log(int index, Object caption) {
            addEntry(index, String.valueOf(caption));
            return this;
        }

        public Chain log(int index, Object caption, Object value) {
            addEntry(index, caption + ": " + value);
            return this;
        }

        public Chain log(int index, Object caption, Object value, Object unit) {
            addEntry(index, caption + ": " + value + " " + unit);
            return this;
        }

        public void update() {
            for (List<String> lines : sections.values()) {
                for (String htmlLine : lines) {
                    if (dsTelemetry != null) {
                        dsTelemetry.addLine(htmlLine);
                    }
                    if (dashTelemetry != null) {
                        // Strip HTML tags so FTC Dashboard displays clean text instead of raw <font> tags
                        dashTelemetry.addLine(stripHtml(htmlLine));
                    }
                }
            }

            sections.clear();

            if (dsTelemetry != null) {
                dsTelemetry.update();
            }
            if (dashTelemetry != null) {
                dashTelemetry.update();
            }
        }
    }

    private static String stripHtml(String html) {
        return html.replaceAll("<[^>]*>", "");
    }

    private static boolean hasFormatSpecifier(String text) {
        return text.matches(".*(?<!%)%[a-zA-Z0-9.+-]+.*");
    }

    private static void addEntry(int index, String formattedLine) {
        sections.computeIfAbsent(index, k -> new ArrayList<>()).add(formattedLine);
    }

    // --- Chainable HTML Text Builder ---
    public static class fText {
        public static final String GREEN  = "#00FF00";
        public static final String YELLOW = "#FFD700";
        public static final String RED    = "#FF4444";
        public static final String BLUE    = "#4444FF";

        private String content;
        private Double numericValue = null;

        public fText(Object text) {
            this.content = String.valueOf(text);
            if (text instanceof Number) {
                this.numericValue = ((Number) text).doubleValue();
            }
        }

        public static fText of(Object text) {
            return new fText(text);
        }

        public fText decimals(int places) {
            if (numericValue != null) {
                this.content = String.format(Locale.US, "%." + places + "f", numericValue);
            }
            return this;
        }

        public fText bold() {
            this.content = "<b>" + this.content + "</b>";
            return this;
        }

        public fText italic() {
            this.content = "<i>" + this.content + "</i>";
            return this;
        }

        public fText underline() {
            this.content = "<u>" + this.content + "</u>";
            return this;
        }

        public fText big() {
            this.content = "<big>" + this.content + "</big>";
            return this;
        }

        public fText small() {
            this.content = "<small>" + this.content + "</small>";
            return this;
        }

        public fText color(String hexColor) {
            this.content = "<font color=\"" + hexColor + "\">" + this.content + "</font>";
            return this;
        }

        public fText lowWarn(double warnBelow, double dangerBelow) {
            if (numericValue == null) return this;
            if (numericValue <= dangerBelow) return color(RED);
            if (numericValue <= warnBelow)   return color(YELLOW);
            return color(GREEN);
        }

        public fText highWarn(double warnAbove, double dangerAbove) {
            if (numericValue == null) return this;
            if (numericValue >= dangerAbove) return color(RED);
            if (numericValue >= warnAbove)   return color(YELLOW);
            return color(GREEN);
        }

        public fText inRange(double minOk, double maxOk) {
            if (numericValue == null) return this;
            return (numericValue >= minOk && numericValue <= maxOk) ? color(GREEN) : color(RED);
        }

        public fText boolColor(boolean condition) {
            return color(condition ? GREEN : RED);
        }

        public fText rawWrap(String openTag, String closeTag) {
            this.content = openTag + this.content + closeTag;
            return this;
        }

        @Override
        public String toString() {
            return content;
        }
    }
}

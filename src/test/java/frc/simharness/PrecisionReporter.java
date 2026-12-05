package frc.simharness;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * Quantitative precision collector for Tiers 1-5. Writes {@code build/precision-scorecard.json}
 * (strict RFC-8259 JSON with {@code null} for non-finite values and proper string escaping), {@code
 * build/precision-scorecard.txt}, and HTML-escaped {@code build/precision-scorecard.html}.
 */
public final class PrecisionReporter {
  public enum GateMode {
    LOWER_IS_BETTER,
    HIGHER_IS_BETTER,
    EXACT_TARGET
  }

  public record Entry(
      int tier,
      String id,
      String label,
      double measured,
      double targetBest,
      double maxTolerance,
      String unit,
      boolean lowerIsBetter,
      GateMode gateMode,
      boolean passed,
      double precisionPct,
      String grade) {}

  private static final Map<String, Entry> ENTRIES =
      Collections.synchronizedMap(new LinkedHashMap<>());

  static {
    Runtime.getRuntime().addShutdownHook(new Thread(PrecisionReporter::flushToDisk));
  }

  private PrecisionReporter() {}

  public static void recordLowerIsBetter(
      int tier,
      String id,
      String label,
      double measured,
      double targetBest,
      double maxTolerance,
      String unit) {
    boolean finite = Double.isFinite(measured) && Double.isFinite(maxTolerance);
    boolean passed = finite && measured <= maxTolerance + 1e-9;
    double span = Math.max(1e-9, maxTolerance - targetBest);
    double rawPct = finite ? 100.0 * (1.0 - Math.max(0.0, measured - targetBest) / span) : 0.0;
    double pct = passed ? Math.max(70.0, Math.min(100.0, rawPct)) : Math.max(0.0, rawPct);
    String grade = computeGrade(passed, pct);
    ENTRIES.put(
        id,
        new Entry(
            tier,
            id,
            label,
            measured,
            targetBest,
            maxTolerance,
            unit,
            true,
            GateMode.LOWER_IS_BETTER,
            passed,
            pct,
            grade));
  }

  public static void recordExactTarget(
      int tier,
      String id,
      String label,
      double measured,
      double targetValue,
      double maxAbsError,
      String unit) {
    boolean finite = Double.isFinite(measured) && Double.isFinite(targetValue);
    double err = finite ? Math.abs(measured - targetValue) : Double.POSITIVE_INFINITY;
    boolean passed = finite && err <= maxAbsError + 1e-9;
    double pct = passed ? Math.max(80.0, 100.0 * (1.0 - err / Math.max(1e-9, maxAbsError))) : 0.0;
    String grade = computeGrade(passed, pct);
    ENTRIES.put(
        id,
        new Entry(
            tier,
            id,
            label,
            measured,
            targetValue,
            maxAbsError,
            unit,
            false,
            GateMode.EXACT_TARGET,
            passed,
            pct,
            grade));
  }

  public static void recordHigherIsBetter(
      int tier,
      String id,
      String label,
      double measured,
      double targetBest,
      double minAcceptable,
      String unit) {
    boolean finite = Double.isFinite(measured) && Double.isFinite(minAcceptable);
    boolean passed = finite && measured >= minAcceptable - 1e-9;
    double span = Math.max(1e-9, targetBest - minAcceptable);
    double rawPct =
        finite ? 100.0 * Math.min(1.0, Math.max(0.0, (measured - minAcceptable) / span)) : 0.0;
    double pct = passed ? Math.max(75.0, Math.min(100.0, 75.0 + 25.0 * (rawPct / 100.0))) : 0.0;
    String grade = computeGrade(passed, pct);
    ENTRIES.put(
        id,
        new Entry(
            tier,
            id,
            label,
            measured,
            targetBest,
            minAcceptable,
            unit,
            false,
            GateMode.HIGHER_IS_BETTER,
            passed,
            pct,
            grade));
  }

  private static String computeGrade(boolean passed, double pct) {
    if (!passed) {
      return "FAIL";
    }
    if (pct >= 93.0) {
      return "A+";
    }
    if (pct >= 85.0) {
      return "A";
    }
    return "PASS";
  }

  public static synchronized void flushToDisk() {
    if (ENTRIES.isEmpty()) {
      return;
    }
    try {
      Path buildDir = Paths.get("build");
      Files.createDirectories(buildDir);
      List<Entry> list = new ArrayList<>(ENTRIES.values());

      writeJson(buildDir.resolve("precision-scorecard.json"), list);
      writeTextTable(buildDir.resolve("precision-scorecard.txt"), list);
      writeHtmlReport(buildDir.resolve("precision-scorecard.html"), list);
    } catch (IOException e) {
      System.err.println("PrecisionReporter failed to write scorecard: " + e.getMessage());
    }
  }

  /**
   * Formats a JSON payload for {@code entries} using strict RFC-8259 numbers and string escaping.
   */
  public static String formatJson(List<Entry> list) {
    StringBuilder sb = new StringBuilder();
    sb.append("{\n  \"entries\": [\n");
    for (int i = 0; i < list.size(); i++) {
      Entry e = list.get(i);
      sb.append("    {\"tier\": ")
          .append(e.tier())
          .append(", \"id\": \"")
          .append(escapeJson(e.id()))
          .append("\", \"label\": \"")
          .append(escapeJson(e.label()))
          .append("\", \"measured\": ")
          .append(formatJsonNumber(e.measured(), "%.4f"))
          .append(", \"targetBest\": ")
          .append(formatJsonNumber(e.targetBest(), "%.4f"))
          .append(", \"maxTolerance\": ")
          .append(formatJsonNumber(e.maxTolerance(), "%.4f"))
          .append(", \"unit\": \"")
          .append(escapeJson(e.unit()))
          .append("\", \"lowerIsBetter\": ")
          .append(e.lowerIsBetter())
          .append(", \"gateMode\": \"")
          .append(e.gateMode().name())
          .append("\", \"passed\": ")
          .append(e.passed())
          .append(", \"precisionPct\": ")
          .append(formatJsonNumber(e.precisionPct(), "%.1f"))
          .append(", \"grade\": \"")
          .append(escapeJson(e.grade()))
          .append("\"}")
          .append((i + 1 < list.size()) ? ",\n" : "\n");
    }
    sb.append("  ]\n}\n");
    return sb.toString();
  }

  static String formatJsonNumber(double value, String fmt) {
    if (!Double.isFinite(value)) {
      return "null";
    }
    double normalized = (value == 0.0) ? 0.0 : value;
    return String.format(Locale.ROOT, fmt, normalized);
  }

  static String escapeJson(String s) {
    if (s == null) {
      return "";
    }
    StringBuilder out = new StringBuilder(s.length() + 8);
    for (int i = 0; i < s.length(); i++) {
      char c = s.charAt(i);
      switch (c) {
        case '\\' -> out.append("\\\\");
        case '"' -> out.append("\\\"");
        case '\n' -> out.append("\\n");
        case '\r' -> out.append("\\r");
        case '\t' -> out.append("\\t");
        default -> {
          if (c < 0x20) {
            out.append(String.format(Locale.ROOT, "\\u%04x", (int) c));
          } else {
            out.append(c);
          }
        }
      }
    }
    return out.toString();
  }

  static String escapeHtml(String s) {
    if (s == null) {
      return "";
    }
    return s.replace("&", "&amp;")
        .replace("<", "&lt;")
        .replace(">", "&gt;")
        .replace("\"", "&quot;")
        .replace("'", "&#39;");
  }

  private static String formatGateThreshold(Entry e) {
    return switch (e.gateMode()) {
      case LOWER_IS_BETTER -> String.format(Locale.ROOT, "<= %.3f %s", e.maxTolerance(), e.unit());
      case HIGHER_IS_BETTER -> String.format(Locale.ROOT, ">= %.3f %s", e.maxTolerance(), e.unit());
      case EXACT_TARGET ->
          String.format(
              Locale.ROOT, "%.1f +/- %.2f %s", e.targetBest(), e.maxTolerance(), e.unit());
    };
  }

  private static void writeJson(Path out, List<Entry> list) throws IOException {
    Files.writeString(out, formatJson(list), StandardCharsets.UTF_8);
  }

  private static void writeTextTable(Path out, List<Entry> list) throws IOException {
    StringBuilder sb = new StringBuilder();
    sb.append(
        "====================================================================================================\n");
    sb.append(" FLUX 10413 — AUTOMATED TIER 1-5 PRECISION & HARDWARE-SIMULATION SCORECARD\n");
    sb.append(
        "====================================================================================================\n");
    sb.append(
        String.format(
            Locale.ROOT,
            " %-6s | %-36s | %-18s | %-18s | %-10s\n",
            "TIER",
            "CHECK / SOLVER / HARDWARE GATE",
            "MEASURED VALUE",
            "GATE THRESHOLD",
            "GRADE"));
    sb.append(
        "----------------------------------------------------------------------------------------------------\n");
    for (Entry e : list) {
      String measuredStr =
          Double.isFinite(e.measured())
              ? String.format(Locale.ROOT, "%.3f %s", e.measured(), e.unit())
              : ("N/A " + e.unit());
      String gateStr = formatGateThreshold(e);
      String gradeStr = String.format(Locale.ROOT, "%s (%.0f%%)", e.grade(), e.precisionPct());
      sb.append(
          String.format(
              Locale.ROOT,
              " Tier %d | %-36s | %-18s | %-18s | %-10s\n",
              e.tier(),
              e.label(),
              measuredStr,
              gateStr,
              gradeStr));
    }
    sb.append(
        "====================================================================================================\n");
    Files.writeString(out, sb.toString(), StandardCharsets.UTF_8);
  }

  private static void writeHtmlReport(Path out, List<Entry> list) throws IOException {
    StringBuilder sb = new StringBuilder();
    sb.append("<!DOCTYPE html><html><head><meta charset='utf-8'>");
    sb.append("<title>FLUX 10413 — Tier 1-5 Precision Scorecard</title>");
    sb.append("<style>body{background:#212020;color:#fff;font-family:sans-serif;padding:24px;}");
    sb.append("h1{color:#2B7BFF;}table{border-collapse:collapse;width:100%;margin-top:16px;}");
    sb.append("th,td{border:1px solid #3a3a3a;padding:10px 14px;text-align:left;}");
    sb.append("th{background:#254BA0;}tr:nth-child(even){background:#2a2929;}");
    sb.append(
        ".pass{color:#4ade80;font-weight:bold;}.fail{color:#f87171;font-weight:bold;}</style>");
    sb.append("</head><body><h1>FLUX 10413 — Automated Tier 1–5 Precision Scorecard</h1>");
    sb.append(
        "<table><tr><th>Tier</th><th>Metric</th><th>Measured</th><th>Gate</th><th>Grade</th></tr>");
    for (Entry e : list) {
      String cls = e.passed() ? "pass" : "fail";
      String measuredText =
          Double.isFinite(e.measured())
              ? String.format(Locale.ROOT, "%.3f %s", e.measured(), e.unit())
              : ("N/A " + e.unit());
      sb.append(
          String.format(
              Locale.ROOT,
              "<tr><td>Tier %d</td><td>%s</td><td>%s</td><td>%s</td><td class='%s'>%s"
                  + " (%.0f%%)</td></tr>",
              e.tier(),
              escapeHtml(e.label()),
              escapeHtml(measuredText),
              escapeHtml(formatGateThreshold(e)),
              cls,
              escapeHtml(e.grade()),
              e.precisionPct()));
    }
    sb.append("</table></body></html>");
    Files.writeString(out, sb.toString(), StandardCharsets.UTF_8);
  }
}

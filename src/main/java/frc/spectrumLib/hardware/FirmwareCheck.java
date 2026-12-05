package frc.spectrumLib.hardware;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Finds firmware problems in a group of devices of one type: a version that differs from the most
 * common one in the group, or one that could not be read.
 *
 * <p>Pure, so it runs on logged inputs and in replay.
 */
public final class FirmwareCheck {
    private FirmwareCheck() {}

    /**
     * One line per problem; empty when every device reads the same version.
     *
     * @param versions "" or starting with "unknown" means unread
     */
    public static List<String> problems(String[] names, String[] versions) {
        List<String> out = new ArrayList<>();
        Map<String, Integer> counts = new HashMap<>();
        for (int i = 0; i < versions.length; i++) {
            if (unread(versions[i])) {
                out.add(names[i] + ": firmware not read (" + versions[i] + ")");
            } else {
                counts.merge(versions[i], 1, Integer::sum);
            }
        }
        String expected = null;
        int best = 0;
        boolean tie = false;
        for (var e : counts.entrySet()) {
            if (e.getValue() > best) {
                expected = e.getKey();
                best = e.getValue();
                tie = false;
            } else if (e.getValue() == best) {
                tie = true;
            }
        }
        if (counts.size() > 1) {
            for (int i = 0; i < versions.length; i++) {
                if (!unread(versions[i]) && (tie || !versions[i].equals(expected))) {
                    out.add(
                            names[i]
                                    + ": firmware "
                                    + versions[i]
                                    + (tie ? " (versions split evenly)" : ", others " + expected));
                }
            }
        }
        return out;
    }

    private static boolean unread(String v) {
        return v == null || v.isEmpty() || v.startsWith("unknown");
    }
}

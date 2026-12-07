package botracing.train;

import java.util.List;

public record Persona(String id, String displayName, String className, String brief, double targetRatio) {

    public static final List<Persona> ALL = List.of(
            new Persona("smooth", "Silk", "SmoothLineDriver",
                    "Smooth racing-line specialist. Plans the ideal line in init, carries speed through corners, "
                            + "steers gently with almost no corrections and never touches the walls. Goal: the fastest clean laps.", 0),
            new Persona("aggressive", "Blaze", "LateBrakerDriver",
                    "Aggressive late braker. Brakes as late and as hard as possible, uses boost on every straight, "
                            + "dives down the inside to overtake when a car is ahead. Accepts small risks. Goal: fastest laps.", 0),
            new Persona("defender", "Bastion", "DefenderDriver",
                    "Defensive racer. Fast, but when a car is close behind (otherGap < 0 and within about 15 m) "
                            + "it moves toward the inside of the next corner to cover the overtaking line, then returns to "
                            + "the racing line. Must not cause wall hits. Goal: fast laps, hard to pass.", 0),
            new Persona("rookie", "Pip", "RookieDriver",
                    "Cautious rookie. Stays near the centre of the road, brakes early, rarely boosts and leaves lots of "
                            + "room to other cars. It is the easy rival: aim for lap times about 15% slower than a good "
                            + "racing-line driver, consistently, without leaving the road.", 1.15));

    public static Persona byId(String id) {
        for (Persona p : ALL) if (p.id.equals(id)) return p;
        throw new IllegalArgumentException("Unknown persona '" + id + "'. Known: smooth, aggressive, defender, rookie");
    }

    public double score(double meanTime, double referenceMean) {
        if (!Double.isFinite(meanTime)) return Double.POSITIVE_INFINITY;
        if (targetRatio <= 0) return meanTime;
        return Math.abs(meanTime - targetRatio * referenceMean);
    }

    public String scoringRule(double referenceMean) {
        if (targetRatio <= 0) {
            return String.format(java.util.Locale.ROOT,
                    "Score = mean one-lap time over the 6 suite runs (lower is better; the racing-line baseline scores %.2f s). Any DNF scores infinity.",
                    referenceMean);
        }
        return String.format(java.util.Locale.ROOT,
                "Score = |mean one-lap suite time - %.2f s| (the target is %.0f%% of the baseline's %.2f s; lower is better). Any DNF scores infinity.",
                targetRatio * referenceMean, targetRatio * 100, referenceMean);
    }

    public Persona tagged(String tag) {
        String slug = tag.toLowerCase(java.util.Locale.ROOT).replaceAll("[^a-z0-9]+", "-").replaceAll("^-|-$", "");
        if (slug.isEmpty()) throw new IllegalArgumentException("--tag needs letters or digits: " + tag);
        StringBuilder suffix = new StringBuilder();
        for (String part : slug.split("-")) suffix.append(Character.toUpperCase(part.charAt(0))).append(part.substring(1));
        return new Persona(id + "-" + slug, displayName + " (" + tag + ")", className + suffix, brief, targetRatio);
    }
}

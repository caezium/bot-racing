package botracing.train;

import java.util.ArrayList;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

public final class MockModelClient implements ModelClient {

    public enum Canned { BROKEN, NAN, NONDETERMINISTIC, FORBIDDEN, STATIC_STATE, VALID_SLOW, VALID_FAST }

    private static final Pattern CLASS_NAME = Pattern.compile("Class name: (\\w+)");

    private final List<Canned> script;
    private final List<String> prompts = new ArrayList<>();
    private int next;

    public MockModelClient(List<Canned> script) {
        this.script = List.copyOf(script);
    }

    public static MockModelClient demo() {
        return new MockModelClient(List.of(Canned.BROKEN, Canned.VALID_SLOW, Canned.NONDETERMINISTIC, Canned.VALID_FAST));
    }

    @Override
    public String modelName() {
        return "mock";
    }

    public List<String> prompts() {
        return prompts;
    }

    @Override
    public Reply complete(String instructions, String input) {
        prompts.add(input);
        Matcher m = CLASS_NAME.matcher(input);
        String className = m.find() ? m.group(1) : "MockDriver";
        Canned which = script.get(Math.min(next, script.size() - 1));
        next++;
        String source = source(which).replace("__CLASS__", className);
        return new Reply("Here is the driver.\n\n```java\n" + source + "```\n\n- canned reply: " + which + "\n", 0, 0);
    }

    public static String source(Canned which) {
        return switch (which) {
            case BROKEN -> """
                    import botracing.api.*;

                    public class __CLASS__ implements Driver {
                        public void init(TrackInfo map) { }
                        public Controls decide(Observation obs) {
                            return new Controls(1, 0, 0, 0)   // missing semicolon
                        }
                    }
                    """;
            case NAN -> """
                    import botracing.api.*;

                    public class __CLASS__ implements Driver {
                        public void init(TrackInfo map) { }
                        public Controls decide(Observation obs) {
                            double steer = obs.speed() > 5 ? 0.0 / 0.0 : 0;   // NaN once moving
                            return new Controls(1, 0, steer, 0);
                        }
                    }
                    """;
            case NONDETERMINISTIC -> pursuit(17, "1 - (new Object().hashCode() % 7) * 0.01");
            case FORBIDDEN -> pursuit(17, "1").replace("public void init(TrackInfo map) { }",
                    "public void init(TrackInfo map) { long t = System.nanoTime(); }");
            case STATIC_STATE -> pursuit(17, "1").replace("public class __CLASS__ implements Driver {",
                    "public class __CLASS__ implements Driver {\n    private static int calls;")
                    .replace("double speed =", "calls++;\n        double speed =");
            case VALID_SLOW -> pursuit(16, "1");
            case VALID_FAST -> pursuit(19, "1");
        };
    }

    private static String pursuit(double planGrip, String throttleScale) {
        return """
                import botracing.api.*;

                public class __CLASS__ implements Driver {
                    public void init(TrackInfo map) { }

                    public Controls decide(Observation obs) {
                        double speed = Math.max(0, obs.forwardSpeed());
                        int target = 0;
                        for (int i = 0; i < Observation.AHEAD_COUNT; i++)
                            if (Observation.aheadDistance(i) <= 7 + speed * 0.45) target = i;
                        double steer = clamp(Math.atan2(obs.aheadY(target), obs.aheadX(target)) * 2.2, -1, 1);
                        double safe = 40;
                        for (int i = 0; i < Observation.AHEAD_COUNT; i++) {
                            double corner = Math.sqrt(GRIP / Math.max(Math.abs(obs.aheadCurvature(i)), 1e-4));
                            safe = Math.min(safe, Math.sqrt(corner * corner + 2 * 18 * Observation.aheadDistance(i)));
                        }
                        double throttle = speed < safe ? clamp((safe - speed) / 3, 0, 1) : 0;
                        throttle = clamp(throttle * (SCALE), 0, 1);
                        double brake = speed > safe + 1.5 ? clamp((speed - safe) / 5, 0, 1) : 0;
                        return new Controls(throttle, brake, steer, 0);
                    }

                    private static final double GRIP = PLAN;

                    private static double clamp(double v, double lo, double hi) {
                        return v < lo ? lo : (v > hi ? hi : v);
                    }
                }
                """.replace("PLAN", Double.toString(planGrip)).replace("SCALE", throttleScale);
    }
}

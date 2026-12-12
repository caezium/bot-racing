package botracing.game;

import botracing.api.Controls;
import botracing.api.Observation;
import java.awt.BasicStroke;
import java.awt.Color;
import java.awt.Graphics2D;
import java.awt.geom.Ellipse2D;
import java.awt.geom.Line2D;
import java.awt.geom.Path2D;
import java.util.Locale;

final class TelemetryOverlay {
        private static final Color AQUA = new Color(96, 236, 227);
        private static final Color GOLD = new Color(255, 218, 81);
        private static final Color RED = new Color(255, 105, 91);
        private static final Color BACK = new Color(20, 25, 32, 239);
        private static final Color ROAD_POINT = new Color(248, 249, 255);
        private static final Color RIVAL = new Color(255, 158, 94);
        private static final Color OUTLINE = new Color(19, 25, 34, 200);
        private static final BasicStroke BRACKET_BORDER = new BasicStroke(.60f, BasicStroke.CAP_ROUND, BasicStroke.JOIN_ROUND);
        private static final BasicStroke BRACKET_STROKE = new BasicStroke(.32f, BasicStroke.CAP_ROUND, BasicStroke.JOIN_ROUND);
        private static final Path2D BRACKETS = brackets();
        private static final int FORWARD = Observation.RAY_COUNT / 2;

        private TelemetryOverlay() {}

        // Use the observed pose so the tips stay on the sampled edges between physics ticks.
        static void paintSensors(Graphics2D world, Observation o) {
                Graphics2D g = (Graphics2D) world.create();
                g.translate(o.x(), o.y());
                g.rotate(o.heading());
                rays(g, o);
                roadAhead(g, o);
                rivals(g, o);
                g.dispose();
        }

        private static void rays(Graphics2D g, Observation o) {
                for (int i = 0; i < Observation.RAY_COUNT; i++) {
                        double a = Math.toRadians(Observation.rayAngleDegrees(i));
                        double d = o.ray(i);
                        double x = Math.cos(a) * d, y = Math.sin(a) * d;
                        boolean front = i == FORWARD;
                        Line2D ray = new Line2D.Double(0, 0, x, y);
                        g.setStroke(new BasicStroke(front ? .64f : .42f));
                        g.setColor(new Color(14, 22, 31, 150));
                        g.draw(ray);
                        g.setStroke(new BasicStroke(front ? .38f : .2f));
                        g.setColor(front ? GOLD : AQUA);
                        g.draw(ray);
                        if (d < Observation.RAY_MAX) {
                                double r = front ? .63 : .45;
                                Ellipse2D dot = new Ellipse2D.Double(x - r, y - r, r * 2, r * 2);
                                g.fill(dot);
                                g.setColor(Palette.INK);
                                g.setStroke(new BasicStroke(.18f));
                                g.draw(dot);
                        }
                }
        }

        private static void roadAhead(Graphics2D g, Observation o) {
                for (int i = 0; i < Observation.AHEAD_COUNT; i++) {
                        double x = o.aheadX(i), y = o.aheadY(i);
                        g.setColor(Palette.INK);
                        g.fill(new Ellipse2D.Double(x - .68, y - .68, 1.36, 1.36));
                        g.setColor(ROAD_POINT);
                        g.fill(new Ellipse2D.Double(x - .48, y - .48, .96, .96));
                }
        }

        private static Path2D brackets() {
                Path2D path = new Path2D.Double();
                for (int x : new int[]{-1, 1}) {
                        for (int y : new int[]{-1, 1}) {
                                path.moveTo(x * 1.50, y * 2.36);
                                path.lineTo(x * 2.36, y * 2.36);
                                path.lineTo(x * 2.36, y * 1.50);
                        }
                }
                return path;
        }

        private static void rivals(Graphics2D g, Observation o) {
                // Positions are car-relative. Undo the combined heading and camera rotation at each marker.
                var pose = g.getTransform();
                double angle = Math.atan2(pose.getShearY(), pose.getScaleX());
                for (int i = 0; i < o.otherCount(); i++) {
                        g.translate(o.otherX(i), o.otherY(i));
                        g.rotate(-angle);
                        g.setStroke(BRACKET_BORDER);
                        g.setColor(OUTLINE);
                        g.draw(BRACKETS);
                        g.setStroke(BRACKET_STROKE);
                        g.setColor(RIVAL);
                        g.draw(BRACKETS);
                        g.setTransform(pose);
                }
        }

        static void panel(Graphics2D screen, int height, String name, Observation o, Controls c) {
                Graphics2D g = (Graphics2D) screen.create();
                g.translate(16, (height - 234) / 2);
                g.setColor(BACK);
                g.fillRoundRect(0, 0, 230, 234, 14, 14);
                g.setColor(Palette.TEXT);
                g.setFont(Palette.font(16, true));
                g.drawString(name, 14, 25);
                g.setColor(AQUA);
                g.setFont(Palette.font(12, true));
                g.drawString("ROAD EDGE   /   " + Observation.RAY_COUNT + " RAYS", 14, 50);
                g.setColor(GOLD);
                g.setFont(Palette.font(15, true));
                g.drawString("Forward", 14, 74);
                double d = o.ray(FORWARD);
                right(g, d >= Observation.RAY_MAX ? (int) Observation.RAY_MAX + " m+" :
                                String.format(Locale.ROOT, "%.1f m", d), 74);
                g.setColor(Palette.MUTED);
                g.setFont(Palette.font(12, true));
                g.drawString("DRIVER OUTPUT", 14, 103);
                meter(g, 128, "Throttle", c.throttle, Palette.GOOD, false);
                meter(g, 157, "Brake", c.brake, RED, false);
                meter(g, 186, "Steer", c.steering, AQUA, true);
                meter(g, 215, "Boost", c.boost, Palette.ACCENT, false);
                g.dispose();
        }

        private static void meter(Graphics2D g, int y, String label, double amount, Color color, boolean steer) {
                g.setFont(Palette.font(14, false));
                g.setColor(Palette.TEXT);
                g.drawString(label, 14, y);
                g.setColor(new Color(65, 72, 80));
                g.fillRoundRect(78, y - 9, 80, 8, 6, 6);
                int origin = steer ? 118 : 78;
                int width = (int) Math.round(amount * (steer ? 40 : 80));
                g.setColor(color);
                g.fillRoundRect(origin + Math.min(0, width), y - 9, Math.abs(width), 8, 5, 5);
                if (steer) {
                        g.setColor(Palette.TEXT);
                        g.fillRect(origin - 1, y - 12, 2, 14);
                }
                long percent = Math.round(Math.abs(amount) * 100);
                right(g, steer && percent > 0 ? percent + (amount < 0 ? " L" : " R") : percent + "%", y);
        }

        private static void right(Graphics2D g, String value, int y) {
                g.drawString(value, 216 - g.getFontMetrics().stringWidth(value), y);
        }
}

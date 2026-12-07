package botracing.game;

import botracing.sim.Car;
import botracing.sim.Track;

import java.awt.BasicStroke;
import java.awt.Color;
import java.awt.Graphics2D;
import java.awt.RenderingHints;
import java.awt.geom.AffineTransform;
import java.awt.geom.Path2D;
import java.awt.geom.RoundRectangle2D;
import java.awt.image.BufferedImage;

public final class TrackRenderer {

        public static final double SCALE = 7.5;
        private static final double MARGIN = 30;

        private final Track track;
        private final Path2D centerline = new Path2D.Double();
        private final double minX, minY, maxX, maxY;
        private BufferedImage cache;

        public TrackRenderer(Track track) {
                this.track = track;
                double x0 = Double.MAX_VALUE, y0 = Double.MAX_VALUE, x1 = -Double.MAX_VALUE, y1 = -Double.MAX_VALUE;
                for (int i = 0; i < track.sampleCount(); i++) {
                        double x = track.x(i), y = track.y(i);
                        if (i == 0) centerline.moveTo(x, y);
                        else centerline.lineTo(x, y);
                        x0 = Math.min(x0, x);
                        y0 = Math.min(y0, y);
                        x1 = Math.max(x1, x);
                        y1 = Math.max(y1, y);
                }
                centerline.closePath();
                minX = x0 - MARGIN;
                minY = y0 - MARGIN;
                maxX = x1 + MARGIN;
                maxY = y1 + MARGIN;
        }

        public Track track() { return track; }

        public double worldWidth() { return maxX - minX; }
        public double worldHeight() { return maxY - minY; }
        public double minX() { return minX; }
        public double minY() { return minY; }

        public void paintTrack(Graphics2D g, boolean detailed) {
                g.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);
                double wall = track.wallDistance() * 2, road = track.roadWidth();
                stroke(g, Palette.WALL, wall + 0.8);
                stroke(g, Palette.RUNOFF, wall);
                stroke(g, Palette.EDGE, road + 0.6);
                stroke(g, Palette.ROAD, road - 0.6);
                if (detailed) paintStartLine(g);
        }

        private void stroke(Graphics2D g, Color color, double width) {
                g.setColor(color);
                g.setStroke(new BasicStroke((float) width, BasicStroke.CAP_ROUND, BasicStroke.JOIN_ROUND));
                g.draw(centerline);
        }

        private void paintStartLine(Graphics2D g) {
                Track.Sample s = track.sample(0);
                AffineTransform old = g.getTransform();
                g.translate(s.x(), s.y());
                g.rotate(s.heading());
                double half = track.halfWidth(), cell = 1.0;
                int cells = (int) Math.round(2 * half / cell);
                for (int row = 0; row < 2; row++) {
                        for (int c = 0; c < cells; c++) {
                                g.setColor((row + c) % 2 == 0 ? Color.WHITE : Palette.INK);
                                g.fill(new java.awt.geom.Rectangle2D.Double(-row * cell, -half + c * cell, cell, cell));
                        }
                }
                g.setTransform(old);
        }

        // Reuse one road image instead of redrawing the track each frame.
        public BufferedImage cachedImage() {
                if (cache == null) {
                        int w = (int) Math.ceil(worldWidth() * SCALE), h = (int) Math.ceil(worldHeight() * SCALE);
                        cache = new BufferedImage(w, h, BufferedImage.TYPE_INT_RGB);
                        Graphics2D g = cache.createGraphics();
                        g.setColor(Palette.GRASS);
                        g.fillRect(0, 0, w, h);
                        g.scale(SCALE, SCALE);
                        g.translate(-minX, -minY);
                        paintTrack(g, true);
                        g.dispose();
                }
                return cache;
        }

        public static void paintCar(Graphics2D g, double x, double y, double heading, Color color, boolean highlight, float alpha) {
                AffineTransform old = g.getTransform();
                java.awt.Composite oldComposite = g.getComposite();
                if (alpha < 1) g.setComposite(java.awt.AlphaComposite.getInstance(java.awt.AlphaComposite.SRC_OVER, alpha));
                g.translate(x, y);
                g.rotate(heading);
                double l = Car.LENGTH, w = Car.WIDTH;
                RoundRectangle2D body = new RoundRectangle2D.Double(-l / 2, -w / 2, l, w, 0.9, 0.9);
                g.setColor(new Color(0, 0, 0, 50));
                g.fill(new RoundRectangle2D.Double(-l / 2 + 0.25, -w / 2 + 0.35, l, w, 0.9, 0.9));
                g.setColor(color);
                g.fill(body);
                if (highlight) {
                        g.setColor(Color.WHITE);
                        g.setStroke(new BasicStroke(0.3f));
                        g.draw(body);
                }
                g.setColor(new Color(30, 34, 40, 200));
                g.fill(new RoundRectangle2D.Double(l * 0.08, -w * 0.36, l * 0.22, w * 0.72, 0.3, 0.3));
                g.setTransform(old);
                g.setComposite(oldComposite);
        }

        public AffineTransform paintFitted(Graphics2D g, int x, int y, int w, int h) {
                double s = Math.min(w / worldWidth(), h / worldHeight());
                AffineTransform t = new AffineTransform();
                t.translate(x + (w - worldWidth() * s) / 2, y + (h - worldHeight() * s) / 2);
                t.scale(s, s);
                t.translate(-minX, -minY);
                AffineTransform old = g.getTransform();
                g.transform(t);
                g.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);
                g.setColor(Palette.MUTED);
                g.setStroke(new BasicStroke((float) Math.max(track.roadWidth(), 2.5 / s), BasicStroke.CAP_ROUND, BasicStroke.JOIN_ROUND));
                g.draw(centerline);
                Track.Sample start = track.sample(0);
                g.setColor(Color.WHITE);
                double r = 3.5 / s;
                g.fill(new java.awt.geom.Ellipse2D.Double(start.x() - r, start.y() - r, 2 * r, 2 * r));
                g.setTransform(old);
                return t;
        }
}

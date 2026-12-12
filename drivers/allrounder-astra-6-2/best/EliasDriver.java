import botracing.api.*;

public class EliasDriver implements Driver {
    private TrackInfo map;
    private double[] lineX, lineY, pace;
    private double lane, steer;
    private int passSide;

    public void init(TrackInfo track) {
        map = track;
        int n = map.sampleCount();
        lineX = map.xs();
        lineY = map.ys();
        double[] offset = new double[n];
        double limit = map.roadWidth() * .5 - 2.4;
        // Relax a string within the road boundaries, projecting each update onto its cross-section.
        for (int sweep = 0; sweep < 110; sweep++) {
            int step = sweep < 40 ? 13 : sweep < 80 ? 7 : 3;
            for (int i = 0; i < n; i++) {
                int left = Math.floorMod(i - step, n), right = (i + step) % n;
                double nx = -Math.sin(map.heading(i)), ny = Math.cos(map.heading(i));
                double dx = .5 * (lineX[left] + lineX[right]) - lineX[i];
                double dy = .5 * (lineY[left] + lineY[right]) - lineY[i];
                offset[i] = clamp(offset[i] + .65 * (nx * dx + ny * dy), -limit, limit);
                lineX[i] = map.x(i) + nx * offset[i];
                lineY[i] = map.y(i) + ny * offset[i];
            }
        }
        pace = new double[n];
        for (int i = 0; i < n; i++) {
            int a = Math.floorMod(i-5, n), b = (i+5) % n;
            double ux = lineX[i]-lineX[a], uy = lineY[i]-lineY[a];
            double vx = lineX[b]-lineX[i], vy = lineY[b]-lineY[i];
            double k = 2 * Math.abs(ux*vy - uy*vx) / Math.max(.001,
                    Math.hypot(ux,uy)*Math.hypot(vx,vy)*Math.hypot(ux+vx,uy+vy));
            pace[i] = Math.min(54, Math.sqrt(22.4 / Math.max(.001, k)));
        }
        for (int j = 2*n-1; j >= 0; j--) {
            int i = j % n, next = (i+1) % n;
            double ds = Math.hypot(lineX[next]-lineX[i],lineY[next]-lineY[i]);
            pace[i] = Math.min(pace[i], Math.sqrt(pace[next]*pace[next] + 51*ds));
        }
    }

    public Controls decide(Observation car) {
        double v = Math.max(0,car.forwardSpeed());
        int n = lineX.length;
        double index = car.trackS() / map.sampleSpacing();
        int ahead = (int)Math.round(index + (5 + .31*v)/map.sampleSpacing()) % n;
        int here = (int)Math.round(index + (1 + .09*v)/map.sampleSpacing()) % n;
        double targetSpeed = pace[here];
        double shift = 0;
        boolean threat = false;
        double leftRoom = Math.min(car.ray(0), car.ray(1)*.86);
        double rightRoom = Math.min(car.ray(8), car.ray(7)*.86);
        for (int i=0; i<car.otherCount(); i++) {
            double x = car.otherX(i), y = car.otherY(i);
            if (x < -3 || x > 11 + .36*v || Math.abs(y) > 4.1) continue;
            if (car.otherVx(i) > 1.8 && x > 5) continue;
            threat = true;
            if (passSide == 0) {
                passSide = rightRoom + y*(-1.5) > leftRoom + y*1.5 ? 1 : -1;
            }
            double room = passSide == 1 ? rightRoom : leftRoom;
            if (room > 3.7) {
                double planned = (lineX[ahead]-map.x(ahead))*(-Math.sin(map.heading(ahead)))
                        + (lineY[ahead]-map.y(ahead))*Math.cos(map.heading(ahead));
                double safeLane = clamp(car.trackOffset()+y+3.6*passSide,
                        -map.roadWidth()*.5+1.7, map.roadWidth()*.5-1.7);
                shift = safeLane - planned;
            }
            if (Math.abs(y)<2.7 && x>0 && x<7 && (room<4 || car.otherVx(i)<-3))
                targetSpeed = Math.min(targetSpeed, Math.max(6,car.otherSpeed(i)-1));
            break;
        }
        if (!threat) passSide = 0;
        lane += clamp(shift-lane, -.078, .078);
        double heading = map.heading(ahead);
        double dx = lineX[ahead]-lane*Math.sin(heading)-car.x();
        double dy = lineY[ahead]+lane*Math.cos(heading)-car.y();
        double lateral = dy*Math.cos(car.heading()) - dx*Math.sin(car.heading());
        double yaw = 2*v*lateral / Math.max(4, dx*dx+dy*dy);
        double authority = Math.min(2.6,Math.min(Math.max(.25,v/5.5),25.76/Math.max(v,1)));
        double wanted = clamp(yaw / authority, -1, 1);
        steer += clamp(wanted-steer,-.14,.14);
        double gas = clamp(.72 + .27*(targetSpeed-v),0,1);
        double brake = clamp((v-targetSpeed-.3)/4,0,1);
        double boost = !threat && car.onRoad() && targetSpeed > v+4 && Math.abs(steer)<.45 ? 1 : 0;
        return new Controls(gas,brake,steer,boost);
    }

    private static double clamp(double x, double min, double max) {
        return Math.max(min, Math.min(max,x));
    }
}

import botracing.api.*;
import static java.lang.Math.*;

public final class VectorDriverAstra63 implements Driver {
    private int n;
    private double step, bias;
    private double[] x, y, limit, span;

    private double clamp(double v, double lo, double hi) {
        return max(lo, min(hi, v));
    }

    private double distance(int i, int j) {
        double dx = x[j] - x[i], dy = y[j] - y[i];
        return sqrt(dx*dx + dy*dy);
    }

    private double bend(int i, int stride) {
        int a = (i+n-stride)%n, b = (i+stride)%n;
        return 2*((x[i]-x[a])*(y[b]-y[i]) - (x[b]-x[i])*(y[i]-y[a]))
                / max(0.001, distance(a,i)*distance(i,b)*distance(a,b));
    }

    @Override
    public void init(TrackInfo map) {
        n = map.sampleCount()/4;
        step = map.length()/n;
        x = new double[n];
        y = new double[n];
        span = new double[n];
        limit = new double[n];
        double[] nx = new double[n], ny = new double[n], offset = new double[n];
        for (int i=0; i<n; i++) {
            int j = (int)round(i*step/map.sampleSpacing());
            x[i] = map.x(j);
            y[i] = map.y(j);
            nx[i] = -sin(map.heading(j));
            ny[i] = cos(map.heading(j));
        }
        double width = map.roadWidth()/2 - 0.95;
        // Equalize signed curvature between neighbors. Wider stencils shape linked bends first.
        for (int stride=4; stride>0; stride/=2) {
            for (int pass=0; pass<180; pass++) {
                for (int i=0; i<n; i++) {
                    int a = (i+n-stride)%n, b = (i+stride)%n;
                    double delta = bend(i,stride) - 0.495*(bend(a,stride)+bend(b,stride));
                    double move = clamp(0.26*distance(a,i)*distance(i,b)*delta,
                                        -width-offset[i], width-offset[i]);
                    offset[i] += move;
                    x[i] += nx[i]*move;
                    y[i] += ny[i]*move;
                }
            }
        }
        // Store squared speed so a backward braking pass is linear in path length.
        for (int i=0; i<n; i++) {
            span[i] = distance(i, (i+1)%n);
            limit[i] = 22.7/max(0.006, abs(bend(i,2)));
        }
        for (int pass=0; pass<2; pass++) {
            for (int i=n-1; i>=0; i--) {
                limit[i] = min(limit[i], limit[(i+1)%n] + 2*32*span[i]);
            }
        }
    }

    @Override
    public Controls decide(Observation o) {
        double v = max(0, o.forwardSpeed());
        double s = o.trackS()/step;
        int i = (int)s % n;
        double t = s-floor(s);
        double speed = sqrt((1-t)*limit[i] + t*limit[(i+1)%n]);
        double look = 5.5 + 0.27*v + t*span[i];
        while (look > span[i]) {
            look -= span[i];
            i = (i+1)%n;
        }
        int j = (i+1)%n;
        t = look/span[i];
        double dx = x[i] + t*(x[j]-x[i]) - o.x();
        double dy = y[i] + t*(y[j]-y[i]) - o.y();
        double c = cos(o.heading()), h = sin(o.heading());
        double forward = c*dx + h*dy, right = c*dy - h*dx;

        double shift = 0;
        for (int k=0; k<o.otherCount(); k++) {
            double gap = o.otherX(k);
            if (gap<1 || gap>16 || o.otherVx(k)>0.5) continue;
            double side = o.otherY(k) + 0.24*o.otherVy(k);
            if (abs(side)>2.7) continue;
            double dir = abs(bias)>0.4 ? signum(bias) : (side>0 ? -1 : 1);
            if (o.ray(dir<0 ? 0 : 8)<3.6) dir = -dir;
            shift = dir*max(0, 3.1 + dir*side);
            shift = clamp(shift, -o.ray(0)+0.7, o.ray(8)-0.7);
            break;
        }
        bias += clamp(shift-bias, -0.1, 0.1);
        right += bias;
        if (!o.onRoad() || o.ray(4)<4) {
            forward = o.aheadX(3);
            right = o.aheadY(3);
            speed = min(speed, 19);
        }
        double radius = max(5.5, max(v/2.6, v*v/25.76));
        double steer = clamp(2*right*radius/max(1, forward*forward + right*right), -1, 1);
        double accel = 0.4 + 0.0071*v*v + 12*(speed-v);
        boolean boost = o.onRoad() && accel>24 && o.boostEnergy()>0 && abs(bias)<1
                && (v<28 || limit[(i+4)%n]>(v+3)*(v+3));
        return new Controls(clamp(accel/15,0,1),clamp(-accel/30,0,1),steer,boost ? 1 : 0);
    }
}

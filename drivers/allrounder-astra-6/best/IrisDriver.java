import botracing.api.*;

public class IrisDriver implements Driver {
    private double[] limits;
    private double spacing, width, lane, steering;
    private int count, passSide, passUntil;
    private static final double GRIP = 22.2;
    public void init(TrackInfo map) {
        count = map.sampleCount();
        spacing = map.sampleSpacing();
        width = map.roadWidth() * 0.5;
        limits = new double[count];
        lane = steering = 0;
        passSide = passUntil = 0;
        for (int i = 0; i < count; i++) {
            double curvature = 0;
            for (int j = -2; j <= 2; j++) curvature = Math.max(curvature, Math.abs(map.curvature((i+j+count)%count)));
            limits[i] = Math.min(51, Math.sqrt(GRIP / Math.max(0.0001, curvature)));
        }
        for (int lap = 0; lap < 3; lap++)
            for (int i = count-1; i >= 0; i--)
                limits[i] = Math.min(limits[i], Math.sqrt(limits[(i+1)%count]*limits[(i+1)%count] + 42*spacing));
    }
    public Controls decide(Observation o) {
        double speed = Math.max(0, o.forwardSpeed());
        int index = ((int)(o.trackS()/spacing))%count;
        double safe = limits[index];
        double left = Math.min(o.ray(0), o.ray(1)*0.866);
        double right = Math.min(o.ray(8), o.ray(7)*0.866);
        double leftClear = left, rightClear = right;
        boolean blocked = false;
        for (int i = 0; i < o.otherCount(); i++) {
            double x=o.otherX(i), y=o.otherY(i);
            if (x > -6 && x < 22) {
                if (y < -1) leftClear = Math.min(leftClear, Math.abs(y)-1.3);
                if (y > 1) rightClear = Math.min(rightClear, Math.abs(y)-1.3);
            }
        }
        if (o.tick() > passUntil) passSide=0;
        for (int i=0; i<o.otherCount(); i++) {
            double x=o.otherX(i), y=o.otherY(i);
            if (x>0 && x<Math.max(15,speed*1.1) && Math.abs(y)<2.8 && o.otherVx(i)<1) {
                blocked=true;
                if (passSide==0) {
                    if (leftClear>4.3 || rightClear>4.3) {
                        passSide=leftClear>rightClear ? -1:1;
                        passUntil=o.tick()+130;
                    }
                }
                if (passSide==0 || x<10) safe=Math.min(safe, Math.max(8,o.otherSpeed(i)+(x-9)*0.55));
            }
        }
        if ((passSide<0 && left<2.4) || (passSide>0 && right<2.4)) passSide=0;
        double desiredLane=passSide*Math.min(3.4,width-2.5);
        lane += clamp(desiredLane-lane,-0.055,0.055);
        double look = 7.5 + speed*0.42;
        int target=0;
        for(int i=0;i<Observation.AHEAD_COUNT;i++) if(Observation.aheadDistance(i)<=look) target=i;
        double angle=o.aheadHeading(target);
        double tx=o.aheadX(target)-Math.sin(angle)*lane;
        double ty=o.aheadY(target)+Math.cos(angle)*lane;
        double curvature=2*ty/Math.max(20,tx*tx+ty*ty);
        double yawLimit=Math.min(Math.min(Math.max(speed,1)/5.5,2.6),25.76/Math.max(speed,1));
        double desired=curvature*speed/Math.max(0.1,yawLimit)-0.10*o.lateralSpeed()/Math.max(8,speed);
        desired=clamp(desired,-1,1);
        steering += clamp(desired-steering,-0.09,0.09);
        if(Math.abs(o.trackOffset())>width-1 || Math.abs(o.headingError())>0.65) safe=Math.min(safe,23);
        double throttle=clamp((safe-speed)*0.7,0,1);
        double brake=clamp((speed-safe-0.4)*0.3,0,1);
        double boost=(!blocked && speed>18 && safe>speed+3 && Math.abs(steering)<0.3 && Math.abs(o.trackOffset())<width-2 && o.ray(4)>50 && o.boostEnergy()>0.15)?1:0;
        return new Controls(throttle,brake,clamp(steering,-1,1),boost);
    }
    private static double clamp(double v,double lo,double hi){ return Math.max(lo,Math.min(hi,v)); }
}

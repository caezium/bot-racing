package botracing.api;

// The keyboard and every bot plug into the same race.
public interface Driver {

        void init(TrackInfo map);

        Controls decide(Observation obs);
}

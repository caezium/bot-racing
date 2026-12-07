package botracing.game;

import botracing.api.Controls;
import botracing.api.Driver;
import botracing.api.Observation;
import botracing.api.TrackInfo;

public final class KeyboardDriver implements Driver {
        private final KeyState keys;

        public KeyboardDriver(KeyState keys) {
                this.keys = keys;
        }

        @Override
        public void init(TrackInfo map) {

        }

        @Override
        public Controls decide(Observation obs) {
                double throttle = keys.throttle() ? 1 : 0;
                double brake = keys.brake() ? 1 : 0;
                double steering = (keys.right() ? 1 : 0) - (keys.left() ? 1 : 0);
                double boost = keys.boost() ? 1 : 0;
                return new Controls(throttle, brake, steering, boost);
        }
}

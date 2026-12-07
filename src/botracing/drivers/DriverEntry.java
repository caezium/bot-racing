package botracing.drivers;

import botracing.api.Driver;

import java.util.function.Supplier;

public record DriverEntry(String id, String displayName, String description, Kind kind, Supplier<Driver> factory) {

        public enum Kind { BASELINE, TRAINED, CUSTOM }

        public Driver create() {
                return factory.get();
        }
}

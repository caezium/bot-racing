package botracing.drivers;

import botracing.api.Driver;

import java.util.function.Supplier;

public record DriverEntry(String id, String displayName, String description, Kind kind,
                          Supplier<Driver> factory, String model, String style) {

        public DriverEntry(String id, String displayName, String description, Kind kind, Supplier<Driver> factory) {
                this(id, displayName, description, kind, factory, kind == Kind.CUSTOM ? "Custom" : "Unknown", "—");
        }

        public enum Kind { BASELINE, TRAINED, CUSTOM }

        public Driver create() {
                return factory.get();
        }
}

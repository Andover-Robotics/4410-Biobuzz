package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.ValueProvider;
import com.acmerobotics.dashboard.config.VariableProvider;
import com.acmerobotics.dashboard.config.reflection.ArrayProvider;
import com.acmerobotics.dashboard.config.reflection.FieldProvider;
import com.acmerobotics.dashboard.config.variable.BasicVariable;
import com.acmerobotics.dashboard.config.variable.ConfigVariable;
import com.acmerobotics.dashboard.config.variable.CustomVariable;

import java.lang.annotation.ElementType;
import java.lang.annotation.Retention;
import java.lang.annotation.RetentionPolicy;
import java.lang.annotation.Target;
import java.lang.reflect.Field;
import java.util.Map;
import java.util.Queue;
import java.util.concurrent.ConcurrentLinkedQueue;

final class DashboardConfig {
    @Retention(RetentionPolicy.RUNTIME)
    @Target(ElementType.FIELD)
    public @interface Tunable {}

    private final Queue<Runnable> pendingEdits = new ConcurrentLinkedQueue<>();

    public DashboardConfig() {}

    public CustomVariable from(Object subsystem) {
        CustomVariable config = new CustomVariable();
        for (Field field : subsystem.getClass().getDeclaredFields()) {
            if (!field.isAnnotationPresent(Tunable.class)) {
                continue;
            }

            field.setAccessible(true);
            if (field.getType() == double[].class) {
                CustomVariable entries = new CustomVariable();
                double[] values = new FieldProvider<double[]>(field, subsystem).get();
                for (int i = 0; i < values.length; i++) {
                    entries.putVariable(Integer.toString(i),
                            bind(new ArrayProvider<Double>(field, subsystem, i)));
                }
                config.putVariable(field.getName(), entries);
            } else {
                config.putVariable(field.getName(),
                        bind(new FieldProvider<>(field, subsystem)));
            }
        }
        return config;
    }

    public void applyPendingEdits() {
        for (Runnable edit; (edit = pendingEdits.poll()) != null; ) {
            edit.run();
        }
    }

    public static CustomVariable copyValues(CustomVariable source) {
        CustomVariable copy = new CustomVariable();
        for (Map.Entry<String, ?> entry : source.entrySet()) {
            String name = entry.getKey();
            ConfigVariable<?> variable = source.getVariable(name);
            if (variable instanceof CustomVariable) {
                copy.putVariable(name, copyValues((CustomVariable) variable));
            } else {
                copy.putVariable(name, new BasicVariable<>(variable.getType(),
                        new VariableProvider<>(variable.getValue())));
            }
        }
        return copy;
    }

    public static void restoreValues(ConfigVariable<?> saved, ConfigVariable<?> live) {
        if (saved == null || saved.getType() != live.getType()) {
            return;
        }
        if (live instanceof CustomVariable) {
            CustomVariable savedGroup = (CustomVariable) saved;
            CustomVariable liveGroup = (CustomVariable) live;
            for (Map.Entry<String, ?> entry : liveGroup.entrySet()) {
                String name = entry.getKey();
                restoreValues(savedGroup.getVariable(name), liveGroup.getVariable(name));
            }
        } else {
            restoreValue(saved, live);
        }
    }

    @SuppressWarnings("unchecked")
    private static <T> void restoreValue(ConfigVariable<?> saved, ConfigVariable<T> live) {
        // The Dashboard type was checked before reaching this leaf.
        live.update((ConfigVariable<T>) saved);
    }

    private <T> BasicVariable<T> bind(ValueProvider<T> target) {
        return new BasicVariable<>(new ValueProvider<T>() {
            private T dashboardValue = target.get();

            @Override
            public T get() {
                return dashboardValue;
            }

            @Override
            public void set(T value) {
                dashboardValue = value;
                pendingEdits.add(() -> target.set(value));
            }
        });
    }
}

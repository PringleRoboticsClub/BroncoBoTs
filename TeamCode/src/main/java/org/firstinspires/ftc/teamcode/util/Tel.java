package org.firstinspires.ftc.teamcode.util;

import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Telemetry that goes to the Driver Station AND to Panels (http://192.168.43.1:8001).
 *
 * In Panels: open the "Graph" widget and add numeric keys such as shooter/rpm and shooter/targetRpm;
 * edit @Configurable values (Shooter, Turret, Hood, Intake, ...) on the "Configurables" page.
 * Numeric values must be passed as numbers (addData("key", double)) to be graphable.
 */
public final class Tel {
    private Tel() {}

    /** Panels refresh period. Lower = smoother graphs (more bandwidth). */
    public static final long PANELS_INTERVAL_MS = 25;

    public static Telemetry create(Telemetry driverStation) {
        PanelsTelemetry.INSTANCE.getTelemetry().setUpdateInterval(PANELS_INTERVAL_MS);
        return new MultipleTelemetry(driverStation, PanelsTelemetry.INSTANCE.getFtcTelemetry());
    }
}

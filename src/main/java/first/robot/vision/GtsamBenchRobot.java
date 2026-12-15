// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.vision;

import static org.wpilib.units.Units.Seconds;

import first.robot.Constants;
import org.wpilib.backend.DataLogTelemetryBackend;
import org.wpilib.backend.NetworkTablesTelemetryBackend;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.framework.TimedRobot;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.system.DataLogManager;
import org.wpilib.telemetry.MultiTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;

// The GTSAM harness on the robot's loop period and logging, with no drive: a bench without SPARKs
// otherwise has REVLib's error daemon climbing to a full core within minutes.
public final class GtsamBenchRobot extends TimedRobot {
  private final GtsamBench bench;

  public GtsamBenchRobot() {
    super(Constants.LOOP_PERIOD.in(Seconds));
    DataLogManager.logNetworkTables(false);
    var dataLog = DataLogManager.getLog();
    DriverStation.startDataLog(dataLog, true);
    TelemetryRegistry.registerBackend(
        "",
        new MultiTelemetryBackend(
            new NetworkTablesTelemetryBackend(NetworkTableInstance.getDefault(), "/Telemetry"),
            new DataLogTelemetryBackend(dataLog, "/Telemetry")));
    if (!GtsamBench.nativesLoad()) {
      throw new IllegalStateException("photonsamJNI did not load");
    }
    bench =
        new GtsamBench(
            Field.loadField(Fields.FRC_2026_REBUILT_WELDED), VisionConstants.VISION.cameras());
  }

  @Override
  public void robotPeriodic() {
    bench.periodic();
  }

  @Override
  public void close() {
    bench.close();
    super.close();
  }
}

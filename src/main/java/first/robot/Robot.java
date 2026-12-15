// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.wpilib.units.Units.Celsius;
import static org.wpilib.units.Units.Joules;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Nanoseconds;
import static org.wpilib.units.Units.Seconds;

import first.robot.mechanisms.Drive;
import first.robot.vision.GtsamBench;
import first.robot.vision.Vision;
import first.robot.vision.VisionConstants;
import java.net.http.HttpClient;
import java.net.http.HttpRequest;
import java.net.http.HttpResponse;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.CompletableFuture;
import org.wpilib.backend.DataLogTelemetryBackend;
import org.wpilib.backend.NetworkTablesTelemetryBackend;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.hardware.hal.util.HalHandleException;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.system.DataLogManager;
import org.wpilib.system.Filesystem;
import org.wpilib.system.RobotController;
import org.wpilib.system.WPILibVersion;
import org.wpilib.telemetry.MultiTelemetryBackend;
import org.wpilib.telemetry.TelemetryRegistry;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;
import org.wpilib.util.AlertDataJNI;
import org.wpilib.util.AlertDataJNI.AlertInfo;

/**
 * The methods in this class are called automatically as described in the OpModeRobot documentation.
 * OpMode classes anywhere in the package (or sub-packages) where this class is located are
 * automatically registered to display in the Driver Station. If you change the name of this class
 * or the package after creating this project, you must also update the Main.java file in the
 * project.
 */
public class Robot extends OpModeRobot {
  public final Drive drive;
  public final PoseEstimator poseEstimator;
  public final TrajectoryLoader trajectories;
  public final CommandGamepad driver = new CommandGamepad(Constants.DRIVER_PORT);

  // Built in the constructor body rather than initialised inline: getTable binds to whichever
  // backend is registered when it is called, and the one this class installs below displaces the
  // framework's.
  private final CommandLog commands;

  // Null where PhotonLib cannot run: the bench Pi.
  private final Optional<Vision> vision;
  private final Optional<GtsamBench> gtsamBench;

  private final TelemetryTable robotLog;
  private final TelemetryTable canLog;
  private final TelemetryTable alertLog;
  private final TelemetryTable radioLog;
  private final TelemetryTable matchLog;
  private final TelemetryTable railLog;
  private final TelemetryTable pdhLog;

  // Nothing this class does may take out the constructor, and a hub that is not on the bus is the
  // ordinary state of a robot on a bench.
  private final PowerDistribution pdh;

  // Toggled every loop rather than fired once, so it clears itself when the alliance turns up.
  private final Alert allianceUnknown =
      new Alert("alliance-unknown", "Driver Station attached with no alliance", Level.HIGH);

  // A non-default state that decides which half of the field the robot drives at belongs in front
  // of the operator before the match, not in the log afterwards.
  private final Alert pathsMirrored =
      new Alert("paths-mirrored", "Paths are mirrored across the field's long axis", Level.LOW);

  private final HttpClient http =
      HttpClient.newBuilder()
          .connectTimeout(
              java.time.Duration.ofMillis((long) Constants.RADIO_TIMEOUT.in(Milliseconds)))
          .build();
  private CompletableFuture<HttpResponse<String>> radioStatus;

  private long lastWakeNanos;

  // The HAL exposes no capability query, so a read it does not implement is discoverable only by
  // making it. Whether it is implemented is fixed for the session, so these are probed once here
  // rather than caught every loop.
  private final boolean hasMrcPower;
  private final boolean hasCommsDisableCount;
  private final boolean hasCpuTemp;
  private final boolean hasSysActive;
  private final boolean hasRail3V3;
  private final boolean hasCanStatus;

  /**
   * This function is run when the robot is first started up and should be used for any
   * initialization code.
   */
  @SuppressWarnings("this-escape")
  public Robot() {
    super(Constants.LOOP_PERIOD.in(Seconds));

    // getLog() starts the manager and NetworkTables capture defaults to on, so flipping the flag
    // after it would write every telemetry signal twice for the window in between.
    DataLogManager.logNetworkTables(false);
    var dataLog = DataLogManager.getLog();
    DriverStation.startDataLog(dataLog, true);

    // Registering at the root prefix closes the backend it displaces, which is the NetworkTables
    // one the framework installed. Leaving it out of this multi turns dashboards off rather than
    // leaving them alone.
    TelemetryRegistry.registerBackend(
        "",
        new MultiTelemetryBackend(
            new NetworkTablesTelemetryBackend(NetworkTableInstance.getDefault(), "/Telemetry"),
            new DataLogTelemetryBackend(dataLog, "/Telemetry")));

    // The backends add the /Telemetry root, so a path written with it lands under it twice.
    robotLog = TelemetryRegistry.getTable("/Robot");
    canLog = robotLog.getTable("Can").getTable("Bus0");
    alertLog = robotLog.getTable("Alerts");
    radioLog = robotLog.getTable("Radio");
    matchLog = TelemetryRegistry.getTable("/Match");
    railLog = robotLog.getTable("Rail3V3");
    pdhLog = robotLog.getTable("Pdh");
    commands = new CommandLog(TelemetryRegistry.getTable("/Commands"), Scheduler.getDefault());
    pdh = openPdh();

    var unavailable = new ArrayList<String>();
    // BatteryVoltage and BrownedOut are the same MRC power interface, and only the voltage has a
    // value to probe by: getVinVoltage warns and returns 0 rather than throwing, and a robot far
    // enough along to run this line is never at 0 V. A failing brownout read returns false, which
    // is also a valid reading, so it is gated on the voltage rather than probed for itself.
    hasMrcPower = RobotController.getBatteryVoltage() > 0;
    if (!hasMrcPower) {
      unavailable.add("BatteryVoltage");
      unavailable.add("BrownedOut");
    }
    hasCommsDisableCount =
        implemented(unavailable, "CommsDisableCount", RobotController::getCommsDisableCount);
    hasCpuTemp = implemented(unavailable, "CpuTemp", RobotController::getCPUTemp);
    hasSysActive = implemented(unavailable, "SysActive", RobotController::isSysActive);
    hasCanStatus =
        implemented(
            unavailable, "Can/Bus0/*", () -> RobotController.getCANStatus(Constants.CAN_BUS));

    // The fault count is what this group is for: it separates a sensor that failed from a rail
    // that browned out under it. The voltage alone is a hardcoded constant on some platforms, so
    // it is logged only alongside the count that makes it worth reading.
    boolean railCurrent =
        implemented(unavailable, "Rail3V3/Current", RobotController::getCurrent3V3);
    boolean railFaults =
        implemented(unavailable, "Rail3V3/FaultCount", RobotController::getFaultCount3V3);
    hasRail3V3 = railCurrent && railFaults;

    if (!unavailable.isEmpty()) {
      new Alert(
              "hal-unimplemented",
              "Signals this platform cannot source: " + String.join(", ", unavailable),
              Level.LOW)
          .set(true);
    }

    // A brownout that held for the whole match and a brownout signal that stopped being written
    // are otherwise the same bytes on disk.
    robotLog.keepDuplicates("BrownedOut");
    radioLog.keepDuplicates("Connected");
    // A property value has to be JSON, so the symbol is quoted inside the string.
    alertLog.setProperty("StartTimes", "unit", "\"s\"");

    logMetadata(TelemetryRegistry.getTable("/Metadata"));

    if (BuildMetadata.GIT_DIRTY) {
      new Alert(
              "deploy-dirty",
              "Deployed from a dirty tree at " + BuildMetadata.GIT_SHA,
              Alert.Level.LOW)
          .set(true);
    }

    // Parsed here rather than at enable: a cold parse costs 63 ms against 0.135 ms for a cached
    // lookup, and the framework offers no once-at-startup hook to pay it in but this constructor.
    trajectories = new TrajectoryLoader(Filesystem.getDeployDirectory().toPath());

    drive =
        new Drive(
            DriveConstants.DRIVE,
            this::path,
            // A method reference, not a lambda over the field: the estimator is built from the
            // drive base two statements below this one, so the field is still blank here.
            this::estimatedPose,
            TelemetryRegistry.getTable("/Drive"),
            TelemetryRegistry.getTable("/Auto"),
            TelemetryRegistry.getTable("/Sim"),
            Scheduler.getDefault());

    // Seeded from the hardware rather than from zeroes, so the first odometry update measures a
    // step the wheels actually took.
    poseEstimator =
        new PoseEstimator(
            drive.getKinematics(),
            drive.getGyroOrientation(),
            drive.getModulePositions(),
            new Pose2d(0, 0, FieldConstants.facingAwayFromDriver(FieldConstants.onRed())),
            TelemetryRegistry.getTable("/Drive"));

    if (Vision.nativesLoad()) {
      vision =
          Optional.of(
              new Vision(
                  VisionConstants.VISION,
                  poseEstimator,
                  drive,
                  TelemetryRegistry.getTable("/Vision"),
                  TelemetryRegistry.getTable("/Sim")));
    } else {
      vision = Optional.empty();
      new Alert("vision-off", "No PhotonLib native for this platform; vision is off", Level.LOW)
          .set(true);
    }

    gtsamBench =
        GtsamBench.ENABLED && vision.isPresent() && GtsamBench.nativesLoad()
            ? Optional.of(
                new GtsamBench(
                    Field.loadField(Fields.FRC_2026_REBUILT_WELDED),
                    VisionConstants.VISION.cameras()))
            : Optional.empty();

    // The safe state of the whole robot is one block a reviewer can read, rather than something
    // they have to know idle() would have defaulted to.
    drive.setDefaultCommand(drive.idle());

    lastWakeNanos = RobotController.getMonotonicTime();
    // The first sendAsync costs ~8 ms while the client starts its machinery, which is over the
    // whole loop period. Paid here, where nothing is timing anything.
    radioStatus = request();

    addPeriodic(this::logAlerts, Constants.ALERT_LOG_PERIOD.in(Seconds));
    addPeriodic(this::logRadio, Constants.RADIO_LOG_PERIOD.in(Seconds));
  }

  private Pose2d estimatedPose() {
    return poseEstimator.getEstimatedPose();
  }

  public Rotation2d driverHeading() {
    return poseEstimator.driverHeading(FieldConstants.onRed());
  }

  // The cache holds every path exactly as it was authored, and both transforms are applied here —
  // on a lookup, which autonomous makes once per schedule and therefore once per enable. They
  // commute, so this ordering is a reading preference and nothing else.
  public PlannedPath path(String name) {
    return FieldConstants.withDashboardMirror(
        FieldConstants.forCurrentAlliance(trajectories.get(name)));
  }

  // Seeded from the path the robot is about to drive, after the same transforms the follower will
  // apply, so the first sample's error is where the robot was placed. A person carries the robot
  // there; the simulated one is carried here.
  public void placeAtStartOf(String pathName) {
    var start = path(pathName).trajectory().start().pose;
    poseEstimator.resetPose(start);
    drive.placeInSim(start);
  }

  // An unimplemented read reports -1098, which is the HAL's not-implemented sentinel rather than
  // a bad handle. Naming the signal here is what puts it in the startup alert.
  private static boolean implemented(List<String> unavailable, String name, Runnable read) {
    try {
      read.run();
      return true;
    } catch (HalHandleException e) {
      unavailable.add(name);
      return false;
    }
  }

  // Construction succeeds with no hub on the bus, so only a read tells. The constructor has
  // already waited for the hub's first frames, and a hub that answers is powered, so 0 V means
  // the read failed.
  private static PowerDistribution openPdh() {
    PowerDistribution pdh;
    try {
      pdh = new PowerDistribution(Constants.CAN_BUS);
    } catch (RuntimeException e) {
      new Alert("power-distribution", "No power distribution hub: " + e.getMessage(), Level.LOW)
          .set(true);
      return null;
    }
    if (pdh.getVoltage() > 0) {
      return pdh;
    }
    pdh.close();
    new Alert("power-distribution", "No power distribution hub answered at startup", Level.LOW)
        .set(true);
    return null;
  }

  @Override
  public void robotPeriodic() {
    // The watchdog times only the work inside the loop, so a late wake raises no overrun alert.
    long wake = getLoopStartTime();
    robotLog.log("LoopDelta", Nanoseconds.of(wake - lastWakeNanos));
    lastWakeNanos = wake;

    if (hasMrcPower) {
      robotLog.log("BatteryVoltage", RobotController.getMeasureBatteryVoltage());
      robotLog.log("BrownedOut", RobotController.isBrownedOut());
    }
    if (hasCommsDisableCount) {
      robotLog.log("CommsDisableCount", RobotController.getCommsDisableCount());
    }
    if (hasCpuTemp) {
      robotLog.log("CpuTemp", RobotController.getMeasureCPUTemp());
    }
    if (hasSysActive) {
      robotLog.log("SysActive", RobotController.isSysActive());
    }

    // The 3.3 V rail feeds the sensors.
    if (hasRail3V3) {
      railLog.log("Voltage", RobotController.getMeasureVoltage3V3());
      railLog.log("Current", RobotController.getMeasureCurrent3V3());
      railLog.log("FaultCount", RobotController.getFaultCount3V3());
    }

    if (pdh != null) {
      robotLog.log("Pdh", pdh);
      pdhLog.log("Temperature", Celsius.of(pdh.getTemperature()));
      pdhLog.log("TotalEnergy", Joules.of(pdh.getTotalEnergy()));
    }

    // Alliance can arrive after the Driver Station connects, so read it every loop.
    var alliance = MatchState.getAlliance();
    matchLog.log("Alliance", alliance.map(Enum::name).orElse("Unknown"));
    matchLog.log("Station", MatchState.getLocation().orElse(0));
    matchLog.log("FmsAttached", RobotState.isFMSAttached());
    matchLog.log("EventName", MatchState.getEventName());
    matchLog.log("MatchType", MatchState.getMatchType().name());
    matchLog.log("MatchNumber", MatchState.getMatchNumber());
    matchLog.log("ReplayNumber", MatchState.getReplayNumber());
    matchLog.log("GameData", MatchState.getGameData().orElse(""));
    matchLog.log("TimeRemaining", Seconds.of(MatchState.getMatchTime()));

    boolean mirrored = FieldConstants.MIRRORED.getAsBoolean();
    matchLog.log("Mirrored", mirrored);
    pathsMirrored.set(mirrored);

    // An attached Driver Station without an alliance would make alliance logic guess.
    allianceUnknown.set(RobotState.isDSAttached() && alliance.isEmpty());

    drive.updateSteerSeeds();
    drive.updateYawRateHistory();
    drive.log();

    // Update before commands so they use this loop's module positions.
    poseEstimator.odometryUpdate(drive.getGyroOrientation(), drive.getModulePositions());
    vision.ifPresent(Vision::periodic);
    gtsamBench.ifPresent(GtsamBench::periodic);
    poseEstimator.log();

    // OpModeRobot does not run the Commands v3 scheduler.
    //
    // A command that throws leaves run() rather than being absorbed, and RobotBase lets it end the
    // program. CompletedWithError is the only place that failure surfaces, so the timeline is
    // flushed on the way out rather than on the next loop there may not be.
    try {
      Scheduler.getDefault().run();
    } finally {
      commands.log();
    }

    if (hasCanStatus) {
      var can = RobotController.getCANStatus(Constants.CAN_BUS);
      canLog.log("Utilization", can.percentBusUtilization);
      canLog.log("ReceiveErrors", can.receiveErrorCount);
      canLog.log("TransmitErrors", can.transmitErrorCount);
      canLog.log("BusOff", can.busOffCount);
      canLog.log("TxFull", can.txFullCount);
    }
  }

  @Override
  public void simulationStart() {
    drive.simulationStart();
  }

  @Override
  public void simulationPeriodic() {
    drive.updateSim();
    vision.ifPresent(Vision::updateSim);
  }

  @Override
  public void close() {
    vision.ifPresent(Vision::close);
    gtsamBench.ifPresent(GtsamBench::close);
    super.close();
  }

  /** This function is called exactly once when the DS first connects. */
  @Override
  public void driverStationConnected() {}

  /**
   * This function is called periodically anytime when no opmode is selected, including when the
   * Driver Station is disconnected.
   */
  @Override
  public void nonePeriodic() {}

  // The request is never waited on: it is started on one callback and read on a later one, so a
  // radio that has gone away costs this thread nothing rather than its timeout.
  private void logRadio() {
    if (!radioStatus.isDone()) {
      return;
    }
    var response = radioStatus.getNow(null);
    radioLog.log("Connected", response != null && response.statusCode() == 200);
    radioLog.log("Status", response == null ? "" : response.body());
    radioStatus = request();
  }

  private CompletableFuture<HttpResponse<String>> request() {
    return http.sendAsync(
            HttpRequest.newBuilder(Constants.RADIO_STATUS)
                .timeout(
                    java.time.Duration.ofMillis((long) Constants.RADIO_TIMEOUT.in(Milliseconds)))
                .build(),
            HttpResponse.BodyHandlers.ofString())
        .exceptionally(e -> null);
  }

  private void logAlerts() {
    // Every constructed Alert is in the array whether or not it ever fired, and a zero start time
    // is what "inactive" means.
    List<AlertInfo> active =
        Arrays.stream(AlertDataJNI.getAlerts()).filter(a -> a.activeStartTime != 0).toList();

    alertLog.log("Ids", active.stream().map(a -> a.group + "/" + a.id).toArray(String[]::new));
    alertLog.log("Texts", active.stream().map(a -> a.text).toArray(String[]::new));
    alertLog.log("Levels", active.stream().map(Robot::levelName).toArray(String[]::new));
    alertLog.log(
        "StartTimes",
        active.stream().mapToDouble(a -> Nanoseconds.of(a.activeStartTime).in(Seconds)).toArray());
    alertLog.log("Uptime", Nanoseconds.of(RobotController.getTime()));
  }

  private static String levelName(AlertInfo alert) {
    return switch (alert.level) {
      case AlertDataJNI.LEVEL_HIGH -> "HIGH";
      case AlertDataJNI.LEVEL_MEDIUM -> "MEDIUM";
      case AlertDataJNI.LEVEL_LOW -> "LOW";
      default -> "UNKNOWN";
    };
  }

  private static void logMetadata(TelemetryTable log) {
    log.log("GitSha", BuildMetadata.GIT_SHA);
    log.log("GitDirty", BuildMetadata.GIT_DIRTY);
    log.log("Branch", BuildMetadata.BRANCH);
    log.log("BuildTime", BuildMetadata.BUILD_TIME);
    log.log("WpilibVersion", WPILibVersion.Version);
    log.log("RevLibVersion", BuildMetadata.REVLIB_VERSION);
    log.log("PhoenixVersion", BuildMetadata.PHOENIX_VERSION);
    log.log("Serial", RobotController.getSerialNumber());
    log.log("TeamNumber", BuildMetadata.TEAM_NUMBER);
  }
}

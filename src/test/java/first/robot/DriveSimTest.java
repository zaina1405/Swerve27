package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.subsystems.drive.DriveConstants;
import java.util.concurrent.CountDownLatch;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.GamepadSim;
import org.wpilib.simulation.SimHooks;

/**
 * Runs the whole robot program in simulation, pushes the joysticks like a driver would, and checks
 * that the robot goes the right way. Run it with "./gradlew test".
 */
class DriveSimTest {
  private static Robot robot;
  private static Thread robotThread;
  private static GamepadSim gamepad;

  @BeforeAll
  static void startRobot() throws InterruptedException {
    assertTrue(HAL.initialize());
    SimHooks.pauseTiming();
    DriverStationSim.resetData();
    DriverStationSim.setDsAttached(true);
    gamepad = new GamepadSim(0); // Has to come after HAL.initialize()
    DriverStationSim.notifyNewData();
    robot = new Robot();
    robotThread = new Thread(robot::startCompetition, "robot");
    robotThread.setDaemon(true);
    robotThread.start();
    SimHooks.waitForProgramStart();

    // The first loop is slow while Java loads everything, so wait until the loop is keeping up
    CountDownLatch warmedUp = new CountDownLatch(1);
    CommandScheduler.getInstance()
        .schedule(
            Commands.waitSeconds(0.5)
                .andThen(Commands.runOnce(warmedUp::countDown))
                .ignoringDisable(true));
    for (int i = 0; i < 500 && warmedUp.getCount() > 0; i++) {
      step(0.02);
      Thread.sleep(2);
    }
    assertEquals(0, warmedUp.getCount(), "Robot loop never started");
  }

  @AfterAll
  static void stopRobot() throws InterruptedException {
    robot.endCompetition();
    robotThread.join(2000);
    SimHooks.resumeTiming();
  }

  @BeforeEach
  void disable() {
    sticks(0.0, 0.0, 0.0);
    DriverStationSim.setEnabled(false);
    step(1.0);
  }

  @Test
  void redForwardDrivesTowardBlueWall() {
    teleop(AllianceStationID.RED_1);
    sticks(1.0, 0.0, 0.0);
    step(2.0);
    assertTrue(pose().getX() > 3.0, "Pose was " + pose());
    assertEquals(0.0, pose().getY(), 0.1);
  }

  @Test
  void blueForwardDrivesTowardRedWall() {
    teleop(AllianceStationID.BLUE_1);
    sticks(1.0, 0.0, 0.0);
    step(2.0);
    assertTrue(pose().getX() < -3.0, "Pose was " + pose());
    assertEquals(0.0, pose().getY(), 0.1);
  }

  @Test
  void leftStickLeftDrivesLeft() {
    teleop(AllianceStationID.RED_1);
    sticks(0.0, 1.0, 0.0);
    step(2.0);
    assertTrue(pose().getY() > 3.0, "Pose was " + pose());
    assertEquals(0.0, pose().getX(), 0.3);
  }

  @Test
  void rightStickLeftTurnsCounterClockwise() {
    teleop(AllianceStationID.RED_1);
    sticks(0.0, 0.0, 0.5);
    step(0.5);
    double degrees = pose().getRotation().getDegrees();
    assertTrue(degrees > 5.0 && degrees < 170.0, "Angle was " + degrees);
    assertEquals(0.0, pose().getTranslation().getNorm(), 0.1);
  }

  @Test
  void holdingAFacesAwayFromDriver() {
    teleop(AllianceStationID.RED_1);
    robot
        .getRobotContainer()
        .getDrive()
        .setPose(new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(90.0)));
    gamepad.setFaceDownButton(true);
    DriverStationSim.notifyNewData();
    step(2.0);
    gamepad.setFaceDownButton(false);
    assertEquals(0.0, pose().getRotation().getDegrees(), 5.0);
  }

  @Test
  void topSpeedIsClose() {
    teleop(AllianceStationID.RED_1);
    sticks(1.0, 0.0, 0.0);
    step(1.5);
    double start = pose().getX();
    step(1.0);
    assertEquals(0.8 * DriveConstants.maxSpeedMetersPerSec, pose().getX() - start, 0.4);
  }

  @Test
  void doesNotMoveWhenDisabled() {
    teleop(AllianceStationID.RED_1);
    DriverStationSim.setEnabled(false);
    sticks(1.0, 0.0, 0.0);
    step(1.0);
    assertEquals(0.0, pose().getTranslation().getNorm(), 0.01);
  }

  // ---------- Helpers ----------

  /** Enables teleop and puts the robot at the middle of the field, facing away from the driver. */
  private static void teleop(AllianceStationID station) {
    DriverStationSim.setAllianceStationId(station);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    step(0.1);
    boolean blue = station == AllianceStationID.BLUE_1;
    robot
        .getRobotContainer()
        .getDrive()
        .setPose(new Pose2d(0.0, 0.0, blue ? Rotation2d.PI : Rotation2d.ZERO));
  }

  /** Pushes the sticks. Forward, left and counter-clockwise are positive here. */
  private static void sticks(double forward, double left, double turn) {
    gamepad.setLeftY(-forward);
    gamepad.setLeftX(-left);
    gamepad.setRightX(-turn);
    DriverStationSim.notifyNewData();
  }

  private static void step(double seconds) {
    for (int i = 0; i < Math.round(seconds / Constants.loopPeriodSecs); i++) {
      DriverStationSim.notifyNewData();
      SimHooks.stepTiming(Constants.loopPeriodSecs);
    }
  }

  private static Pose2d pose() {
    return robot.getRobotContainer().getDrive().getPose();
  }
}

// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD license
// that can be found in the AdvantageKit-License.md file
// at the root directory of this project.

package first.robot.subsystems.drive;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.UnitConversions;

/**
 * Every number that describes our chassis. This is the file to edit when the hardware changes.
 *
 * <p>Search for "MEASURE" to find the placeholders. Those values are starting guesses or come from
 * the 2026 robot, and have to be measured or tuned on the real robot. The README has the steps.
 *
 * <p>Module order is always front left, front right, back left, back right (0, 1, 2, 3).
 */
public class DriveConstants {
  // ---------- Chassis size ----------

  // MEASURE: distance between the CENTERS of the left and right wheels (not the frame, which is
  // 27 in). 21.5 in is a guess from the 2026 PathPlanner file. If it's wrong, the robot turns more
  // or less than the code thinks.
  public static final double trackWidth = UnitConversions.inchesToMeters(21.5);

  // MEASURE: distance between the CENTERS of the front and back wheels.
  public static final double wheelBase = UnitConversions.inchesToMeters(21.5);

  // MEASURE: 3 in wheels have a 1.5 in radius when new, and get smaller as the tread wears. Run
  // "Drive Wheel Radius Characterization" on carpet to get the real number.
  public static final double wheelRadiusMeters = UnitConversions.inchesToMeters(1.5);

  // Distance from the robot's center to each wheel, and where each wheel is (+X forward, +Y left)
  public static final double driveBaseRadius = Math.hypot(trackWidth / 2.0, wheelBase / 2.0);
  public static final Translation2d[] moduleTranslations =
      new Translation2d[] {
        new Translation2d(wheelBase / 2.0, trackWidth / 2.0),
        new Translation2d(wheelBase / 2.0, -trackWidth / 2.0),
        new Translation2d(-wheelBase / 2.0, trackWidth / 2.0),
        new Translation2d(-wheelBase / 2.0, -trackWidth / 2.0)
      };

  // ---------- Speed ----------

  // MEASURE: top speed while driving. 4.0 m/s is the theoretical maximum (see driveKv for the
  // math). The real one is a bit lower, so read it off a graph while driving at full speed.
  public static final double maxSpeedMetersPerSec = 4.0;
  public static final double maxAngularSpeedRadPerSec = maxSpeedMetersPerSec / driveBaseRadius;

  // How often wheel and gyro positions are sampled. Faster than the 50 Hz main loop, so the robot
  // keeps better track of where it is.
  public static final double odometryFrequency = 200.0; // Hz

  // ---------- CAN IDs (from the 2026 robot) ----------

  // MEASURE: Systemcore has 5 CAN ports, CAN_S0 to CAN_S4. Set these to the port you plug into.
  public static final CANPort gyroCanBus = CANPort.CAN_S0;
  public static final CANPort frontLeftCanBus = CANPort.CAN_S0;
  public static final CANPort frontRightCanBus = CANPort.CAN_S0;
  public static final CANPort backLeftCanBus = CANPort.CAN_S0;
  public static final CANPort backRightCanBus = CANPort.CAN_S0;

  public static final int gyroCanId = 9; // Pigeon 2

  public static final int frontLeftDriveCanId = 31;
  public static final int frontRightDriveCanId = 32;
  public static final int backLeftDriveCanId = 34;
  public static final int backRightDriveCanId = 33;

  public static final int frontLeftTurnCanId = 21;
  public static final int frontRightTurnCanId = 22;
  public static final int backLeftTurnCanId = 24;
  public static final int backRightTurnCanId = 23;

  // ---------- Thrifty absolute encoders ----------

  // Which Systemcore analog port each encoder is plugged into. Systemcore reads 0 to 3.3 V, not
  // the roboRIO's 0 to 5 V, so the encoders must be in 3.3 V mode (J2 solder jumper).
  public static final int frontLeftTurnEncoderPort = 0;
  public static final int frontRightTurnEncoderPort = 1;
  public static final int backLeftTurnEncoderPort = 3;
  public static final int backRightTurnEncoderPort = 2;

  // MEASURE: what each encoder reads when its wheel points straight forward. Line the wheels up,
  // then copy "Drive/Module#/TurnAbsoluteRawDegrees" from AdvantageScope. These are the 2026
  // values.
  public static final Rotation2d frontLeftZeroRotation = Rotation2d.fromDegrees(83.52);
  public static final Rotation2d frontRightZeroRotation = Rotation2d.fromDegrees(40.6);
  public static final Rotation2d backLeftZeroRotation = Rotation2d.fromDegrees(68.92);
  public static final Rotation2d backRightZeroRotation = Rotation2d.fromDegrees(164.12);

  // Seen from above, turning a wheel counter-clockwise must make the reading go UP.
  public static final boolean turnAbsoluteEncoderInverted = false;

  // While disabled, copy the Thrifty angle to the motor again if they're further apart than this.
  public static final double turnSeedToleranceRad = UnitConversions.degreesToRadians(2.0);

  // Show a dashboard alert if the two encoders are further apart than this.
  public static final double turnMismatchAlertRad = UnitConversions.degreesToRadians(10.0);

  // ---------- Drive motors (NEO Vortex on Spark Flex) ----------

  public static final DCMotor driveGearbox = DCMotor.getNeoVortex(1);
  public static final double driveMotorReduction = 6.75; // Motor turns per wheel turn
  public static final boolean driveInverted = true; // From 2026, positive must drive forward
  public static final int driveMotorCurrentLimit = 40; // Amps

  // Feedforward: the voltage we already know a speed needs. It does most of the work.
  // MEASURE: kS is the volts needed to barely start moving. Run "Drive Simple FF Characterization".
  public static final double driveKs = 0.0;
  // MEASURE: kV is the volts per rad/s of wheel speed, from the same routine. The starting value is
  // the theoretical one: 6784 rpm / 6.75 = 1005 rpm = 105 rad/s at 12 V, and 12 / 105 = 0.114.
  // (105 rad/s * 0.0381 m radius = 4.0 m/s, which is where the max speed comes from.)
  public static final double driveKv = 0.114;

  // Feedback: fixes the small error that's left.
  // MEASURE: tune kP after kS and kV. Start around 0.0001 and go up slowly.
  public static final double driveKp = 0.0;
  public static final double driveKd = 0.0;

  // ---------- Steering motors (NEO on Spark Max) ----------

  public static final DCMotor turnGearbox = DCMotor.getNeo(1);
  public static final double turnMotorReduction = 25.0; // Motor turns per wheel turn
  public static final double turnEncoderReduction = turnMotorReduction; // Uses the NEO's encoder
  public static final boolean turnInverted = false; // Positive must turn counter-clockwise
  public static final int turnMotorCurrentLimit = 20; // Amps

  // MEASURE: tune this first. The unit is motor output (0 to 1) per motor turn of error. The 2026
  // gain (0.005 per degree) is 0.072 in this unit, which is gentle, so this starts a bit higher.
  // Lower it if the wheels shake, raise it if they're slow to point the right way.
  public static final double turnKp = 0.2;
  public static final double turnKd = 0.0;

  // ---------- SysId ----------

  // Kept small so a test fits in a few meters. Raise them if you have more room.
  public static final double sysIdRampVoltsPerSec = 1.0;
  public static final double sysIdStepVolts = 4.0;
  public static final double sysIdTimeoutSecs = 4.0;

  // ---------- Simulation only (doesn't affect the real robot) ----------

  public static final double driveSimP = 0.05;
  public static final double driveSimD = 0.0;
  public static final double driveSimKs = 0.0;
  public static final double driveSimKv = 0.114;
  public static final double turnSimP = 8.0;
  public static final double turnSimD = 0.0;
}

package first.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.SimDeviceSim;

/**
 * Checks that the real module code turns the Thrifty reading into the right wheel angle.
 *
 * <p>The REVLib beta doesn't simulate the NEO's encoder in tests, so copying the angle into the
 * motor can only be checked on a real robot.
 */
class ModuleIOSparkTest {
  @Test
  void wheelAngleComesFromThriftyEncoder() {
    assertTrue(HAL.initialize());
    Rotation2d[] zeros = {
      DriveConstants.frontLeftZeroRotation,
      DriveConstants.frontRightZeroRotation,
      DriveConstants.backLeftZeroRotation,
      DriveConstants.backRightZeroRotation
    };
    int[] ports = {
      DriveConstants.frontLeftTurnEncoderPort,
      DriveConstants.frontRightTurnEncoderPort,
      DriveConstants.backLeftTurnEncoderPort,
      DriveConstants.backRightTurnEncoderPort
    };
    for (int i = 0; i < 4; i++) {
      var io = new ModuleIOSpark(i);
      // Pretend the wheel is 30 degrees counter-clockwise from straight
      new SimDeviceSim("AnalogEncoder", ports[i])
          .getDouble("Position")
          .set(zeros[i].getRotations() + 30.0 / 360.0);
      var inputs = new ModuleIO.ModuleIOInputs();
      io.updateInputs(inputs);
      assertEquals(30.0, inputs.turnAbsolutePosition.getDegrees(), 0.01);
      assertEquals(zeros[i].getDegrees() + 30.0, inputs.turnAbsoluteRawDegrees, 0.01);
    }
  }

  @Test
  void gyroCodeLoads() {
    assertTrue(HAL.initialize());
    new GyroIOPigeon2().updateInputs(new GyroIO.GyroIOInputs());
  }
}

// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD license
// that can be found in the AdvantageKit-License.md file
// at the root directory of this project.

package first.robot.util;

import com.revrobotics.REVLibError;
import java.util.function.Supplier;
import org.wpilib.driverstation.DriverStationErrors;

public class SparkUtil {
  /**
   * Attempts to run the command until no error is produced. If every attempt fails, the error is
   * sent to the Driver Station, so a motor that kept its old settings doesn't go unnoticed.
   */
  public static void tryUntilOk(int maxAttempts, Supplier<REVLibError> command) {
    REVLibError error = REVLibError.kOk;
    for (int i = 0; i < maxAttempts; i++) {
      error = command.get();
      if (error == REVLibError.kOk) {
        return;
      }
    }
    DriverStationErrors.reportError(
        "Spark setup failed after " + maxAttempts + " tries: " + error, true);
  }
}

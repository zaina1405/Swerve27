# swerve27

Swerve drive code for WPILib 2027 on Systemcore. It's based on Team 6328's
[AdvantageKit Spark swerve template](https://docs.advantagekit.org/getting-started/template-projects/spark-swerve-template),
changed for our hardware: NEO Vortex drive, NEO steering, Thrifty absolute encoders and a Pigeon 2.

WPILib 2027 is still a **beta**, so some names may change before the season.

## Where things are

| File | What it does |
|---|---|
| `DriveConstants` | Every number about our chassis. Edit this one first. |
| `RobotContainer` | Which button runs which command, and the list of auto routines. |
| `DriveCommands` | Turns joysticks into driving. Driver feel is at the top. |
| `Drive` | The subsystem. Splits a robot speed into 4 wheel speeds and tracks the position. |
| `Module` | One wheel. Picks the shortest way to turn and watches for problems. |
| `ModuleIOSpark` | Talks to the real motors and encoders. The only file with REV code for the wheels. |
| `ModuleIOSim` | A fake wheel for simulation. |
| `GyroIOPigeon2` | Talks to the gyro. |
| `SparkOdometryThread` | Samples the wheels and gyro 200 times a second. |

One rule: **anything that moves a motor goes through a command.** `periodic()` only reads sensors,
updates the position and logs. That way two pieces of code can't fight over the wheels.

## Controls (port 0)

| Input | Action |
|---|---|
| Left stick | Drive, relative to the driver |
| Right stick | Turn |
| Hold A | Face straight away from our driver station |
| X | Lock the wheels in an X |
| B | Reset "forward". Press it with the robot facing straight away from you |

Press B before driving. Until then the robot doesn't know which way it's facing.

## Run it without a robot

You need the WPILib 2027 beta, which includes Java 25.

- `./gradlew test` drives a simulated robot and checks that it goes the right way.
- `./gradlew run` runs the simulation. Connect AdvantageScope to watch it.

## First time on the real robot

Put the robot **on blocks** until step 6 is done. Search for `MEASURE` in `DriveConstants` to find
every placeholder. Signals named here are in AdvantageScope.

1. **Encoder voltage.** Solder the J2 jumper on each Thrifty encoder to put it in 3.3 V mode.
   Systemcore powers and reads sensors at 3.3 V, not 5 V like the roboRIO. The encoders are analog,
   even though the cable looks like a PWM one.
2. **Ports and IDs.** Set the CAN ports and check the CAN IDs. Deploy and look for alerts.
3. **Steering direction.** While disabled, turn each wheel counter-clockwise by hand, seen from
   above. `Drive/Module#/TurnPosition` and `TurnAbsoluteRawDegrees` must both go up. If not, flip
   `turnInverted` or `turnAbsoluteEncoderInverted`.
4. **Drive direction.** Roll each wheel forward. `DrivePositionRad` must go up. If not, either
   that wheel's offset is 180° off or `driveInverted` is wrong.
5. **Offsets.** Point all wheels straight forward against a straight bar. Copy each
   `TurnAbsoluteRawDegrees` into the matching `ZeroRotation`. Deploy, then check that
   `TurnPosition` is about 0.
6. **Steering tuning.** Enable and steer. Adjust `turnKp`: lower if it shakes, higher if it's slow.
7. **Size.** Measure wheel center to wheel center for `trackWidth` and `wheelBase`.
8. **Feedforward.** On the floor, run the auto "Drive Simple FF Characterization" for 5 to 10
   seconds, then disable. Copy kS and kV from the console.
9. **Drive tuning.** Raise `driveKp` from about 0.0001 until the measured speed follows the target.
10. **Wheel radius.** Run "Drive Wheel Radius Characterization" on carpet for at least one turn.
11. **Top speed.** Drive flat out and read the speed for `maxSpeedMetersPerSec`. The sticks are
    limited to 80%, so set `TRANSLATION_SCALE` to 1.0 for this test.

The "Drive SysId" autos drive for up to 4 seconds. Leave several meters of space.

Logs are saved to a FAT32 USB stick in the Systemcore.

## Not here yet

- PathPlanner autos: PathPlannerLib doesn't support the 2027 beta yet.
- Limelight vision: `Drive.addVisionMeasurement` is ready for it.

## License

Our code is under the MIT license in `LICENSE`. The parts from Team 6328 and WPILib keep their own
BSD licenses, in `AdvantageKit-License.md` and `WPILib-License.md`.

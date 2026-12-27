package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.Command;
import frc.game.AllianceManager;
import frc.game.FieldConstants;
import frc.game.FieldConstants.Poses;
import frc.game.FieldConstants.Zones;
import frc.robot.commands.factories.DrivetrainCommands;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drivetrain.Drivetrain;
import frc.robot.subsystems.drivetrain.DrivetrainConstants;
import frc.robot.subsystems.superstructure.ShooterTargetCalculator;
import java.util.function.Function;
import org.ciprix.CiprixSettings;
import org.ciprix.util.AllianceFlipUtil;
import org.ciprix.util.security.antitipping.AntiTipping;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/**
 * Red must be the 180 degree mirror of blue for everything alliance dependent, calling the code the
 * way the robot does.
 */
class AllianceMirrorTest {
  private static Drivetrain drivetrain;

  @BeforeAll
  static void setup() throws ReflectiveOperationException {
    assertTrue(HAL.initialize(500, 0));
    CiprixSettings.setFieldSize(FieldConstants.fieldLength, FieldConstants.fieldWidth);
    setAlliance(false);
    drivetrain = TunerConstants.createDrivetrain();
    // Freeze the motor physics so the robot stays at the pose under test.
    var simThread = Drivetrain.class.getDeclaredField("m_simNotifier");
    simThread.setAccessible(true);
    ((Notifier) simThread.get(drivetrain)).stop();
  }

  private static void setAlliance(boolean red) {
    DriverStationSim.setAllianceStationId(red ? AllianceStationID.Red1 : AllianceStationID.Blue1);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    assertEquals(red, AllianceFlipUtil.shouldFlip());
  }

  // ---- Shot on the move ----

  private record Shot(double aimDeg, double rpm) {}

  /** Field velocity is given; the calculator receives robot-relative speeds, as SuperStructure. */
  private static Shot shot(boolean red, boolean hub, Pose2d bluePose, Translation2d blueVelocity) {
    setAlliance(red);
    Pose2d pose = red ? AllianceFlipUtil.flip(bluePose) : bluePose;
    Translation2d field = red ? blueVelocity.unaryMinus() : blueVelocity;
    Translation2d robot = field.rotateBy(pose.getRotation().unaryMinus());
    var calculator = new ShooterTargetCalculator(AllianceManager.getInstance());
    calculator.update(pose, new ChassisSpeeds(robot.getX(), robot.getY(), 0));
    var parameters = calculator.getActiveShotParameters(hub);
    return new Shot(parameters.aimAngle().getDegrees(), parameters.rpm());
  }

  private static double wrap(double degrees) {
    return Math.IEEEremainder(degrees, 360.0);
  }

  @Test
  void shotOnTheMoveRedMirrorsBlue() {
    Pose2d pose = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(20));
    for (boolean hub : new boolean[] {true, false}) {
      for (Translation2d velocity :
          new Translation2d[] {
            new Translation2d(), new Translation2d(1.5, 0), new Translation2d(-0.5, 2.0)
          }) {
        Shot blue = shot(false, hub, pose, velocity);
        Shot red = shot(true, hub, pose, velocity);
        assertEquals(0.0, wrap(red.aimDeg() - blue.aimDeg() - 180.0), 1e-6);
        assertEquals(blue.rpm(), red.rpm(), 1e-6);
      }
    }
  }

  @Test
  void shotOnTheMoveLeadsAgainstTheMotionOnBothAlliances() {
    // Level with the hub, facing it, strafing to the robot's left: the aim must go right.
    Pose2d pose = new Pose2d(2.0, Poses.HUB_CENTER_BLUE.getY(), new Rotation2d());
    for (boolean red : new boolean[] {false, true}) {
      Shot still = shot(red, true, pose, new Translation2d());
      Shot strafing = shot(red, true, pose, new Translation2d(0, 1.5));
      assertTrue(wrap(strafing.aimDeg() - still.aimDeg()) < -1.0);

      Shot approaching = shot(red, true, pose, new Translation2d(1.5, 0));
      assertTrue(approaching.rpm() < still.rpm());
    }
  }

  // ---- Driving assists, through the real command factories ----

  /** Runs the command on the simulated drivetrain and returns the commanded field velocity. */
  private static Translation2d drive(Pose2d pose, Function<Drivetrain, Command> factory)
      throws InterruptedException {
    drivetrain.resetPose(pose);
    Thread.sleep(100);
    Command command = factory.apply(drivetrain);
    command.initialize();
    // Long enough for the acceleration limiters to settle.
    for (int i = 0; i < 40; i++) {
      drivetrain.periodic();
      command.execute();
      Thread.sleep(20);
    }
    var state = drivetrain.getState();
    ChassisSpeeds speeds = drivetrain.getKinematics().toChassisSpeeds(state.ModuleTargets);
    Translation2d field =
        new Translation2d(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond)
            .rotateBy(state.Pose.getRotation());
    command.end(true);
    return field.div(drivetrain.getMaxSpeed().in(MetersPerSecond));
  }

  private static void assertVector(Translation2d expected, Translation2d actual) {
    assertEquals(expected.getX(), actual.getX(), 0.03, "x of " + actual);
    assertEquals(expected.getY(), actual.getY(), 0.03, "y of " + actual);
  }

  @Test
  void plainDriveFollowsTheDriversForward() throws InterruptedException {
    Pose2d pose = new Pose2d(2, 3, Rotation2d.fromDegrees(30));
    Function<Drivetrain, Command> forward =
        d -> DrivetrainCommands.joystickDrive(d, () -> 0.5, () -> 0.0, () -> 0.0);
    setAlliance(false);
    assertVector(new Translation2d(0.5, 0), drive(pose, forward));
    setAlliance(true);
    assertVector(new Translation2d(-0.5, 0), drive(AllianceFlipUtil.flip(pose), forward));
  }

  @Test
  void zoneSuctionPullsToTheMirroredTrench() throws InterruptedException {
    Pose2d pose = new Pose2d(4.0, 7.1, new Rotation2d());
    setAlliance(false);
    Translation2d blue =
        drive(
            pose,
            d ->
                DrivetrainCommands.joystickDriveWithZoneSuction(
                    d, () -> 0, () -> 0, () -> 0, Zones.TRENCH_LEFT_BLUE, 1));
    assertTrue(blue.getX() > 0.1 && blue.getY() > 0.1, "blue " + blue);
    setAlliance(true);
    Translation2d red =
        drive(
            AllianceFlipUtil.flip(pose),
            d ->
                DrivetrainCommands.joystickDriveWithZoneSuction(
                    d, () -> 0, () -> 0, () -> 0, Zones.TRENCH_LEFT_RED, 1));
    assertVector(blue.unaryMinus(), red);
  }

  @Test
  void zoneRepulsionPushesOutOfTheMirroredZone() throws InterruptedException {
    Pose2d pose = new Pose2d(4.2, 6.0, new Rotation2d());
    setAlliance(false);
    Translation2d blue =
        drive(
            pose,
            d ->
                DrivetrainCommands.joystickDriveWithZoneRepulsion(
                    d, () -> 0, () -> 0, () -> 0, Zones.BUMP_LEFT_BLUE, 0.5));
    assertTrue(blue.getX() < -0.1 && blue.getY() > 0.1, "blue " + blue);
    setAlliance(true);
    Translation2d red =
        drive(
            AllianceFlipUtil.flip(pose),
            d ->
                DrivetrainCommands.joystickDriveWithZoneRepulsion(
                    d, () -> 0, () -> 0, () -> 0, Zones.BUMP_LEFT_RED, 0.5));
    assertVector(blue.unaryMinus(), red);
  }

  @Test
  void bumpSuctionMirrors() throws InterruptedException {
    Pose2d pose = new Pose2d(4.2, 5.5, new Rotation2d());
    setAlliance(false);
    Translation2d blue =
        drive(
            pose,
            d ->
                DrivetrainCommands.joystickDriveWithZoneBumpSuction(
                    d,
                    () -> 0,
                    () -> 0,
                    () -> 0,
                    Zones.BUMP_LEFT_BLUE,
                    Zones.BUMP_RIGHT_BLUE,
                    0.5));
    assertVector(new Translation2d(0.5, 0), blue);
    setAlliance(true);
    Translation2d red =
        drive(
            AllianceFlipUtil.flip(pose),
            d ->
                DrivetrainCommands.joystickDriveWithZoneBumpSuction(
                    d, () -> 0, () -> 0, () -> 0, Zones.BUMP_LEFT_RED, Zones.BUMP_RIGHT_RED, 0.5));
    assertVector(blue.unaryMinus(), red);
  }

  @Test
  void targetAssistPullsToTheMirroredTarget() throws InterruptedException {
    Pose2d pose = new Pose2d(2, 2, new Rotation2d());
    Translation2d target = Poses.HUB_CENTER_BLUE.getTranslation();
    setAlliance(false);
    Translation2d blue =
        drive(
            pose,
            d ->
                DrivetrainCommands.joystickDriveTowardsPoint(
                    d, () -> 0, () -> 0, () -> 0, target.getX(), target.getY()));
    assertVector(
        target
            .minus(pose.getTranslation())
            .div(pose.getTranslation().getDistance(target))
            .times(0.3),
        blue);
    setAlliance(true);
    Translation2d mirrored = AllianceFlipUtil.flip(target);
    Translation2d red =
        drive(
            AllianceFlipUtil.flip(pose),
            d ->
                DrivetrainCommands.joystickDriveTowardsPoint(
                    d, () -> 0, () -> 0, () -> 0, mirrored.getX(), mirrored.getY()));
    assertVector(blue.unaryMinus(), red);
  }

  // ---- Anti-tipping ----

  @Test
  void antiTippingIsRobotRelativeWhateverTheHeadingOrAlliance() {
    var antiTipping =
        new AntiTipping(
            DrivetrainConstants.ANTI_TIPPING_KP,
            DrivetrainConstants.TIPPING_THRESHOLD,
            DrivetrainConstants.MAX_SPEED);
    double tilt = Units.degreesToRadians(10);
    double expected = DrivetrainConstants.ANTI_TIPPING_KP * 10;
    for (boolean red : new boolean[] {false, true}) {
      setAlliance(red);
      double yaw = red ? Math.PI : 0;
      // Nose down: drive forward, under the fall.
      var pitched = antiTipping.calculate(new Rotation3d(0, tilt, yaw)).orElseThrow();
      assertEquals(expected, pitched.vxMetersPerSecond, 1e-6);
      assertEquals(0, pitched.vyMetersPerSecond, 1e-6);
      // Right side down: drive right.
      var rolled = antiTipping.calculate(new Rotation3d(tilt, 0, yaw)).orElseThrow();
      assertEquals(0, rolled.vxMetersPerSecond, 1e-6);
      assertEquals(-expected, rolled.vyMetersPerSecond, 1e-6);
      assertTrue(antiTipping.calculate(new Rotation3d(0, 0, yaw)).isEmpty());
    }
  }
}

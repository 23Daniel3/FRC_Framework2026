package frc.robot.subsystems.superstructure;

import static frc.robot.subsystems.superstructure.SuperStructureConstants.*;

/** Regras puras (sem hardware) que liberam ou bloqueiam o tiro. */
final class ShootingGates {
  private ShootingGates() {}

  /**
   * @param distanceFromAllianceWall metros em X a partir da parede da propria alianca
   * @param wasInHubMode resultado do ciclo anterior
   * @return true para mirar no Hub, false para Feed
   */
  static boolean isHubMode(double distanceFromAllianceWall, boolean wasInHubMode) {
    double limit = wasInHubMode ? HUB_MODE_EXIT_X_METERS : HUB_MODE_ENTER_X_METERS;
    return distanceFromAllianceWall <= limit;
  }
}

package frc.robot.subsystems.superstructure;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class ShootingGatesTest {

  @Test
  void hubModeDoesNotFlipInsideTheHysteresisBand() {
    assertTrue(ShootingGates.isHubMode(4.42, true));
    assertFalse(ShootingGates.isHubMode(4.42, false));
  }

  @Test
  void hubModeSwitchesOutsideTheBand() {
    assertTrue(ShootingGates.isHubMode(4.30, false));
    assertFalse(ShootingGates.isHubMode(4.60, true));
  }
}

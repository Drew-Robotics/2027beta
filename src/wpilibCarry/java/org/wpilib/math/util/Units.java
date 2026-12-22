package org.wpilib.math.util;

// A carry: PhotonLib's dev snapshot is built against WPILib alpha-8 and links to Units, which
// https://github.com/wpilibsuite/allwpilib/pull/9621 renamed UnitConversions. Delete this once
// PhotonLib builds against a WPILib that has the rename.
public final class Units {
  private Units() {}

  public static double inchesToMeters(double inches) {
    return UnitConversions.inchesToMeters(inches);
  }
}

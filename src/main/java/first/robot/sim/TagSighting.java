// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.sim;

import java.util.List;

// The tags in a camera's view and facing it, split by whether the field blocks any corner.
public record TagSighting(List<Integer> visible, List<Hidden> hidden) {
  public TagSighting {
    visible = List.copyOf(visible);
    hidden = List.copyOf(hidden);
  }

  // hiddenBy is the field-model part nearest the camera on the first blocked corner's sight line.
  public record Hidden(int id, String hiddenBy) {}
}

package frc.robot.vision;

import static org.wpilib.units.Units.*;

import java.util.List;
import java.util.function.IntPredicate;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

public class VisionConstants {
  public static final double CULLING_DISTANCE = 4.0; // Meters

  public static final double CULLING_AMBIGUITY = 0.1;

  public static final String FRONT_CAMERA_NAME = "ThriftyFront";
  public static final String REAR_CAMERA_NAME = "ThriftyRear";
  public static final String LEFT_CAMERA_NAME = "ThriftyLeft";
  public static final String RIGHT_CAMERA_NAME = "ThriftyRight";

  public static final Transform3d ROBOT_TO_FRONT_CAMERA =
      new Transform3d(
          new Translation3d(Inches.of(12.53), Inches.of(7.5), Inches.of(22.81)),
          new Rotation3d(Radians.zero(), Degrees.of(-15), Degrees.zero()));

  public static final Transform3d ROBOT_TO_REAR_CAMERA =
      new Transform3d(
          new Translation3d(Inches.of(-12.53), Inches.of(8.0), Inches.of(13.507231)),
          new Rotation3d(Radians.zero(), Degrees.of(-20), Degrees.of(180)));

  public static final Transform3d ROBOT_TO_LEFT_CAMERA =
      new Transform3d(
          new Translation3d(Inches.of(-9.5), Inches.of(12.802), Inches.of(20.169281)),
          new Rotation3d(Radians.zero(), Degrees.of(-20), Degrees.of(90)));

  public static final Transform3d ROBOT_TO_RIGHT_CAMERA =
      new Transform3d(
          new Translation3d(Inches.of(-12.6), Inches.of(-11.7), Inches.of(12.829246)),
          new Rotation3d(Radians.zero(), Degrees.of(-20), Degrees.of(-90)));

  public static final VisionCamera FRONT_CAMERA =
      new VisionCamera(FRONT_CAMERA_NAME, ROBOT_TO_FRONT_CAMERA);

  public static final VisionCamera REAR_CAMERA =
      new VisionCamera(REAR_CAMERA_NAME, ROBOT_TO_REAR_CAMERA);

  public static final VisionCamera LEFT_CAMERA =
      new VisionCamera(LEFT_CAMERA_NAME, ROBOT_TO_LEFT_CAMERA);

  public static final VisionCamera RIGHT_CAMERA =
      new VisionCamera(RIGHT_CAMERA_NAME, ROBOT_TO_RIGHT_CAMERA);

  // The standard deviations of our vision estimated poses, which affect correction rate
  public static final Matrix<N3, N1> SINGLE_TAG_STD_DEVS = VecBuilder.fill(0.4, 0.4, 2.0);
  public static final Matrix<N3, N1> MULTI_TAG_STD_DEVS = VecBuilder.fill(0.1, 0.1, 0.5);

  public static final Field FIELD = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);
  public static final List<FieldTag> APRIL_TAGS = FIELD.getTags();

  public static final List<FieldTag> HUB_TAGS_ONLY =
      filterTags(id -> (id >= 2 && id <= 11) || (id >= 18 && id <= 27));
  public static final List<FieldTag> RED_HUB_TAGS_ONLY =
      filterTags(id -> (id >= 2 && id <= 5) || (id >= 8 && id <= 11));
  public static final List<FieldTag> BLUE_HUB_TAGS_ONLY =
      filterTags(id -> (id >= 18 && id <= 21) || (id >= 24 && id <= 27));

  private static List<FieldTag> filterTags(IntPredicate keep) {
    return List.copyOf(APRIL_TAGS.stream().filter(t -> keep.test(t.getID())).toList());
  }
}

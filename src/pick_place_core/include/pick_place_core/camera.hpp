// Simulated colour and depth camera: ray casting of the cell with the noise of a real sensor.
#pragma once

#include <cstdint>
#include <random>
#include <variant>
#include <vector>

#include "pick_place_core/robot.hpp"
#include "pick_place_core/task.hpp"

namespace pick_place {

/// Pinhole camera. ``pose`` is the camera in the base frame: x right, y down, z forward.
struct Camera {
  int width{640}, height{480};
  double fx{570}, fy{570}, cx{319.5}, cy{239.5};
  Pose pose;
  /// Direction of a pixel in the camera frame, scaled to depth 1.
  Vec3 ray(int x, int y) const { return {(x - cx) / fx, (y - cy) / fy, 1}; }
};

Pose looking_at(const Vec3& eye, const Vec3& target);
/// The camera of the standard cell, in front of the table and above it.
Camera cell_camera();
/// The same camera with a small error in position and angle, as after an imperfect calibration.
Camera miscalibrated(const Camera& camera, double position, double angle, std::mt19937& rng);

struct RgbdImage {
  int width{0}, height{0};
  std::vector<uint8_t> rgb;  // row by row
  std::vector<float> depth;  // metres along the optical axis, 0 where the sensor returned nothing
};

struct Solid {
  std::variant<Box, Capsule> shape;
  Vec3 colour;
};

/// Colour of a part, by id.
Vec3 part_colour(int id);
/// Everything the camera can see: table, wall, places, parts, arm and gripper.
std::vector<Solid> cell_solids(const Cell& cell, const std::vector<Part>& parts, const Joints& q, double gripper_width);

struct CameraNoise {
  double colour{0.02};       // standard deviation, full scale 1
  double depth_scale{1};     // multiplies the depth noise of a structured-light sensor, 2 mm at 1.1 m
  double missing{0.02};      // share of pixels without depth
  double light_spread{0.2};  // the brightness changes by up to this share from picture to picture
};

RgbdImage render(const Camera& camera, const std::vector<Solid>& solids, const CameraNoise& noise, std::mt19937& rng);

}  // namespace pick_place

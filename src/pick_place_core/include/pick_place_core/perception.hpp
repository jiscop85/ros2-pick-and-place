// Finds the parts in a colour and depth image: which part, where it stands, how it is turned and how large it is.
#pragma once

#include <map>
#include <string>
#include <vector>

#include "pick_place_core/camera.hpp"

namespace pick_place {

struct PerceptionOptions {
  double min_height{0.012};       // lower things are the table and its markings
  double colour_tolerance{0.09};  // distance to the part's colour, both scaled to the sum 1
  int min_pixels{60};             // smallest top face
  double min_fill{0.75};          // share of the fitted rectangle that must be covered by measured points
  double max_hidden{0.12};        // share of the outline that may lie behind something closer to the camera
  double arm_margin{0.012};       // points this close to the arm belong to the arm
};

struct Detection {
  std::vector<Part> parts;
  std::map<int, std::string> rejected;  // why a part that is partly seen was not reported
};

/// ``camera`` is what the robot believes about the camera; its error becomes an error of the result.
Detection find_parts(const RgbdImage& image, const Camera& camera, const Arm& arm, const Joints& q,
                     const PerceptionOptions& options = {});

}  // namespace pick_place

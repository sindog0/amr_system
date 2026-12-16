#pragma once
#include <string>

namespace robot_interfaces
{
struct PickSlot
{
  std::string object, slot, station, dock;
  int tag;
  double column_offset;
  int level;
  double center_height() const {return 0.665 + 0.2 * (level - 1);}
  explicit operator bool() const {return tag != 0;}
};

inline PickSlot pick_slot(const std::string & id)
{
  if (id.size() != 14 || id[9] < '1' || id[9] > '3') {return {};}
  const int level = id[9] - '0';
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      const auto column = std::to_string(c + 1);
      const auto object = std::string("rack_") + char('a' + r) + "_l0" + id[9] + "_c0" + column;
      const auto slot = std::string("RACK-") + char('A' + r) + "-L0" + id[9] + "-C0" + column;
      if (id == object || id == slot) {
        return {object, slot, std::string("PICK-") + char('A' + r) + "-C0" + column,
          object.substr(0, 6) + "_c0" + column, 8 + 3 * r + c, (c - 1) * 0.8, level};
      }
    }
  }
  return {};
}
}

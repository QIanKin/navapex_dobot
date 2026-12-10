#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <vector>

namespace schedule
{
struct XY
{
  double x, y;
};

double distance(XY a, XY b);

class Grid
{
public:
  Grid(const std::filesystem::path & yaml, double radius);
  bool contains_free(XY point) const;
  bool fits(XY point) const;
  std::vector<XY> astar(XY start, XY goal) const;

private:
  struct Cell {int x, y;};
  bool free(Cell cell) const;
  int index(Cell cell) const;
  XY to_grid(XY point) const;
  XY to_world(int index) const;
  bool segment_clear(XY start, XY goal) const;
  std::optional<int> connect(XY point) const;

  int width_, height_;
  double resolution_, radius_, cosine_, sine_;
  XY origin_;
  std::vector<int8_t> occupancy_;
  std::vector<uint8_t> clear_, moves_;
};
}  // namespace schedule

#pragma once
#include <vector>
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "plan_patrol/map_utils.hpp"

// Sanat galerisi: alanın target oranı (0 - 1) görülene kadar, her adımda en çok yeni yer gösteren noktayı seçer
// Sonucun ilk elemanı robotun başlangıcıdır
std::vector<Cell> select_points(const nav_msgs::msg::OccupancyGrid& free_area, const std::vector<Cell>& safe_points,
  const Cell& start, double range_m, double target);

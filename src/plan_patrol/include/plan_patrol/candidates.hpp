#pragma once
#include <vector>
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "plan_patrol/map_utils.hpp"

// Gezilebilir alana spacing_m metre aralıkla aday nokta koyar
std::vector<Cell> find_points(const nav_msgs::msg::OccupancyGrid& free_area, const Cell& start, double spacing_m);

// Noktanın çevresindeki margin hücrelik dairenin tamamı gezilebilir mi?
bool is_safe(const nav_msgs::msg::OccupancyGrid& free_area, const Cell& p, int margin);

// Duvara margin_m metreden yakın noktaları çıkarır
std::vector<Cell> remove_unsafe(const nav_msgs::msg::OccupancyGrid& free_area, const std::vector<Cell>& points, double margin_m);

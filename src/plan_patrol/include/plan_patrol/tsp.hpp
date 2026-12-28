#pragma once
#include <vector>
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "plan_patrol/map_utils.hpp"

// TSP: noktaları en kısa yola göre sıralar. İlk nokta (başlangıç) sabit kalır, başa dönülmez
std::vector<Cell> order_points(const nav_msgs::msg::OccupancyGrid& free_area, const std::vector<Cell>& points, double margin_m);

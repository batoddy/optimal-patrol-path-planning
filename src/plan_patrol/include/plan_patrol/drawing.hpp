#pragma once
#include <vector>
#include <opencv2/opencv.hpp>
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "plan_patrol/map_utils.hpp"

// Haritayı çizer, area'da 0 olan hücreleri maviye boyar
cv::Mat draw_area(const nav_msgs::msg::OccupancyGrid& map, const nav_msgs::msg::OccupancyGrid& area);

// Planı çizer: gezilebilir alan mavi, elenen adaylar kırmızı, güvenli adaylar yeşil, rota numaralı
cv::Mat draw_plan(const nav_msgs::msg::OccupancyGrid& map, const nav_msgs::msg::OccupancyGrid& free_area,
  const std::vector<Cell>& points, const std::vector<Cell>& safe_points, const std::vector<Cell>& route);

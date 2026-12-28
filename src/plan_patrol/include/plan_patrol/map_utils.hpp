#pragma once
#include <string>
#include "nav_msgs/msg/occupancy_grid.hpp"

// Haritadaki bir hücre. 0. satır en alttadır
struct Cell
{
  int row;
  int col;
};

// Haritadaki bir konum (metre)
struct Point
{
  double x;
  double y;
};

// Harita dosyasını (yaml + pgm) okur, okuyamazsa false döner
bool read_map(const std::string& yaml, nav_msgs::msg::OccupancyGrid& map);

// Hücre haritanın içinde mi?
bool in_map(const nav_msgs::msg::OccupancyGrid& map, int row, int col);

// Metre -> hücre ve hücre -> metre (hücrenin ortası)
Cell to_cell(const nav_msgs::msg::OccupancyGrid& map, double x, double y);
Point to_point(const nav_msgs::msg::OccupancyGrid& map, const Cell& cell);

// start'tan ulaşılabilen hücreleri bulur: free_area'da ulaşılan hücre 0, diğerleri 100
// Ulaşılan hücre sayısını döndürür
int flood_fill(const nav_msgs::msg::OccupancyGrid& map, const Cell& start, nav_msgs::msg::OccupancyGrid& free_area);

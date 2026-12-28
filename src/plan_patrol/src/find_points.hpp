#pragma once
#include <cmath>
#include <vector>
#include "read_map.hpp"

// Gezilebilir alana step_m metre aralıkla nokta koyar
inline std::vector<Cell> find_points(const nav_msgs::msg::OccupancyGrid& free_area, const Cell& start, double step_m)
{
  const int w = free_area.info.width;
  const int h = free_area.info.height;
  const int step = std::lround(step_m / free_area.info.resolution);   // metre -> hücre
  std::vector<Cell> points;

  // Izgara, robotun başlangıcı da bir nokta olacak şekilde hizalı
  for (int row = start.row % step; row < h; row += step)
  {
    for (int col = start.col % step; col < w; col += step)
    {
      if (free_area.data[row * w + col] == 0)
      {
        points.push_back({row, col});
      }
    }
  }
  return points;
}

// Noktanın çevresindeki margin hücrelik dairenin tamamı gezilebilir mi?
inline bool is_safe(const nav_msgs::msg::OccupancyGrid& free_area, const Cell& p, int margin)
{
  const int w = free_area.info.width;
  const int h = free_area.info.height;

  for (int row = p.row - margin; row <= p.row + margin; row++)
  {
    for (int col = p.col - margin; col <= p.col + margin; col++)
    {
      const int d_row = row - p.row;
      const int d_col = col - p.col;
      const bool dairede = d_row * d_row + d_col * d_col <= margin * margin;
      const bool harita_icinde = row >= 0 && row < h && col >= 0 && col < w;

      if (dairede && (!harita_icinde || free_area.data[row * w + col] != 0))
      {
        return false;
      }
    }
  }
  return true;
}

// Duvara margin_m metreden yakın noktaları çıkarır
inline std::vector<Cell> remove_unsafe(const nav_msgs::msg::OccupancyGrid& free_area, const std::vector<Cell>& points, double margin_m)
{
  const int margin = std::lround(margin_m / free_area.info.resolution);   // metre -> hücre
  std::vector<Cell> safe_points;

  for (const Cell& p : points)
  {
    if (is_safe(free_area, p, margin))
    {
      safe_points.push_back(p);
    }
  }
  return safe_points;
}

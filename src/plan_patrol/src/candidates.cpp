#include "plan_patrol/candidates.hpp"

#include <algorithm>
#include <cmath>

std::vector<Cell> find_points(const nav_msgs::msg::OccupancyGrid& free_area, const Cell& start, double spacing_m)
{
  const int w = free_area.info.width;
  const int h = free_area.info.height;
  const int step = std::max(1L, std::lround(spacing_m / free_area.info.resolution));   // metre -> hücre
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

bool is_safe(const nav_msgs::msg::OccupancyGrid& free_area, const Cell& p, int margin)
{
  const int w = free_area.info.width;

  for (int d_row = -margin; d_row <= margin; d_row++)
  {
    for (int d_col = -margin; d_col <= margin; d_col++)
    {
      const int row = p.row + d_row;
      const int col = p.col + d_col;
      const bool in_circle = d_row * d_row + d_col * d_col <= margin * margin;

      if (in_circle && (!in_map(free_area, row, col) || free_area.data[row * w + col] != 0))
      {
        return false;
      }
    }
  }
  return true;
}

std::vector<Cell> remove_unsafe(const nav_msgs::msg::OccupancyGrid& free_area, const std::vector<Cell>& points, double margin_m)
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

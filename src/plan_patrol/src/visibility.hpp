#pragma once
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <vector>
#include "read_map.hpp"

// p'den (d_row, d_col) yönüne tek ışın atar, geçtiği hücreleri visible'a ekler
// eklendi: hücre daha önce eklendiyse 1, aynı hücreyi iki kez yazmamak için
inline void cast_ray(const nav_msgs::msg::OccupancyGrid& free_area, const Cell& p, int d_row, int d_col, int range,
  std::vector<char>& eklendi, std::vector<int>& visible)
{
  const int w = free_area.info.width;
  const int h = free_area.info.height;
  const int adim = std::max(std::abs(d_row), std::abs(d_col));
  bool bitti = false;

  for (int i = 0; i <= adim && !bitti; i++)
  {
    // Robottan kaç satır ve sütun uzaktayız?
    const int r = std::lround(double(d_row) * i / adim);
    const int c = std::lround(double(d_col) * i / adim);
    const int row = p.row + r;
    const int col = p.col + c;

    const bool menzilde = r * r + c * c <= range * range;   // köşeye giden ışın 3.5 m'de durur
    const bool harita_icinde = row >= 0 && row < h && col >= 0 && col < w;

    if (menzilde && harita_icinde && free_area.data[row * w + col] == 0)
    {
      if (eklendi[row * w + col] == 0)
      {
        eklendi[row * w + col] = 1;
        visible.push_back(row * w + col);
      }
    }
    else
    {
      bitti = true;   // duvar veya menzil sonu
    }
  }
}

// p noktasından görülen hücrelerin listesi (hücre numarası = row * w + col)
inline std::vector<int> find_visible(const nav_msgs::msg::OccupancyGrid& free_area, const Cell& p, double range_m)
{
  const int range = std::lround(range_m / free_area.info.resolution);   // metre -> hücre
  std::vector<char> eklendi(free_area.data.size(), 0);
  std::vector<int> visible;

  // Çevredeki karenin dört kenarındaki her hücreye bir ışın
  for (int i = -range; i <= range; i++)
  {
    cast_ray(free_area, p, range, i, range, eklendi, visible);    // üst kenar
    cast_ray(free_area, p, -range, i, range, eklendi, visible);   // alt kenar
    cast_ray(free_area, p, i, range, range, eklendi, visible);    // sağ kenar
    cast_ray(free_area, p, i, -range, range, eklendi, visible);   // sol kenar
  }
  return visible;
}

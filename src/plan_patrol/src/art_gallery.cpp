#include "plan_patrol/art_gallery.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

// p'den (d_row, d_col) yönüne tek ışın atar, geçtiği hücreleri visible'a ekler
// added: hücre daha önce eklendiyse 1, aynı hücreyi iki kez yazmamak için
static void cast_ray(const nav_msgs::msg::OccupancyGrid& free_area, const Cell& p, int d_row, int d_col, int range,
  std::vector<char>& added, std::vector<int>& visible)
{
  const int w = free_area.info.width;
  const int steps = std::max(std::abs(d_row), std::abs(d_col));
  bool blocked = false;

  for (int i = 0; i <= steps && !blocked; i++)
  {
    // Robottan kaç satır ve sütun uzaktayız?
    const int r = std::lround(double(d_row) * i / steps);
    const int c = std::lround(double(d_col) * i / steps);
    const int row = p.row + r;
    const int col = p.col + c;
    const bool in_range = r * r + c * c <= range * range;   // köşeye giden ışın da menzilde durur

    if (in_range && in_map(free_area, row, col) && free_area.data[row * w + col] == 0)
    {
      if (added[row * w + col] == 0)
      {
        added[row * w + col] = 1;
        visible.push_back(row * w + col);
      }
    }
    else
    {
      blocked = true;   // duvar veya menzil sonu
    }
  }
}

// p noktasından görülen hücrelerin listesi (hücre numarası = row * w + col)
static std::vector<int> find_visible(const nav_msgs::msg::OccupancyGrid& free_area, const Cell& p, double range_m)
{
  const int range = std::max(1L, std::lround(range_m / free_area.info.resolution));   // metre -> hücre
  std::vector<char> added(free_area.data.size(), 0);
  std::vector<int> visible;

  // Çevredeki karenin dört kenarındaki her hücreye bir ışın
  for (int i = -range; i <= range; i++)
  {
    cast_ray(free_area, p, range, i, range, added, visible);    // üst kenar
    cast_ray(free_area, p, -range, i, range, added, visible);   // alt kenar
    cast_ray(free_area, p, i, range, range, added, visible);    // sağ kenar
    cast_ray(free_area, p, i, -range, range, added, visible);   // sol kenar
  }
  return visible;
}

// Listedeki hücrelerden kaçı henüz görülmemiş?
static int count_new(const std::vector<int>& visible, const std::vector<char>& seen)
{
  int count = 0;
  for (int i : visible)
  {
    if (seen[i] == 0)
    {
      count++;
    }
  }
  return count;
}

// Listedeki hücreleri görüldü olarak işaretler
static void mark_seen(const std::vector<int>& visible, std::vector<char>& seen)
{
  for (int i : visible)
  {
    seen[i] = 1;
  }
}

std::vector<Cell> select_points(const nav_msgs::msg::OccupancyGrid& free_area, const std::vector<Cell>& safe_points,
  const Cell& start, double range_m, double target)
{
  // 1) Her noktadan görülenleri bir kez hesapla
  std::vector<std::vector<int>> visible;
  for (const Cell& p : safe_points)
  {
    visible.push_back(find_visible(free_area, p, range_m));
  }

  // 2) Başlangıçtan görülenleri işaretle
  const int total = std::count(free_area.data.begin(), free_area.data.end(), 0);
  const std::vector<int> from_start = find_visible(free_area, start, range_m);
  std::vector<char> seen(free_area.data.size(), 0);
  mark_seen(from_start, seen);
  int seen_count = from_start.size();

  // 3) Hedefe ulaşana kadar en iyi noktayı ekle
  std::vector<Cell> selected = {start};
  bool found = true;
  while (found && seen_count < target * total)
  {
    int best = -1;
    int best_new = 0;
    for (size_t k = 0; k < safe_points.size(); k++)
    {
      const int new_count = count_new(visible[k], seen);
      if (new_count > best_new)
      {
        best_new = new_count;
        best = k;
      }
    }

    found = best != -1;   // hiçbir nokta yeni yer göstermiyorsa dur
    if (found)
    {
      selected.push_back(safe_points[best]);
      mark_seen(visible[best], seen);
      seen_count += best_new;

      const Point p = to_point(free_area, safe_points[best]);
      printf("  %2zu: x = %6.2f  y = %6.2f   yeni: %5d hucre   toplam: %%%.1f\n",
        selected.size() - 1, p.x, p.y, best_new, 100.0 * seen_count / total);
    }
  }
  return selected;
}

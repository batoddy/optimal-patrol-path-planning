#include "plan_patrol/tsp.hpp"
#include "plan_patrol/candidates.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <queue>

const double UNREACHABLE = 1e9;
const int MAX_TSP_POINTS = 11;   // başlangıç dahil. Fazlasında bütün sıraları denemek çok uzun sürer

// from'dan bütün hücrelere en kısa yol uzunluğu (metre)
// Flood fill gibi yayılır, her hücreye kaç metrede gelindiğini yazar
static std::vector<double> find_distances(const nav_msgs::msg::OccupancyGrid& free_area, const std::vector<char>& safe, const Cell& from)
{
  const int w = free_area.info.width;
  std::vector<double> distance(free_area.data.size(), UNREACHABLE);
  std::queue<Cell> queue;

  distance[from.row * w + from.col] = 0.0;
  queue.push(from);

  while (!queue.empty())
  {
    const Cell c = queue.front();
    queue.pop();

    // 8 komşuya bak: düz adım 1 hücre, çapraz adım 1.41 hücre
    for (int d_row = -1; d_row <= 1; d_row++)
    {
      for (int d_col = -1; d_col <= 1; d_col++)
      {
        const int row = c.row + d_row;
        const int col = c.col + d_col;

        if (in_map(free_area, row, col) && safe[row * w + col] == 1)
        {
          const double candidate = distance[c.row * w + c.col] + std::hypot(d_row, d_col) * free_area.info.resolution;

          // Bu hücreye daha kısa bir yol bulduysak güncelle, komşularına tekrar baksın
          if (candidate < distance[row * w + col] - 1e-6)
          {
            distance[row * w + col] = candidate;
            queue.push({row, col});
          }
        }
      }
    }
  }
  return distance;
}

// Noktalar arası yol tablosu: table[a][b] = a'dan b'ye kaç metre
static std::vector<std::vector<double>> make_distance_table(const nav_msgs::msg::OccupancyGrid& free_area,
  const std::vector<Cell>& points, int margin)
{
  const int w = free_area.info.width;
  const int h = free_area.info.height;
  const int n = points.size();

  // Robotun geçebileceği hücreler: duvara yakın olmayanlar
  std::vector<char> safe(free_area.data.size(), 0);
  for (int row = 0; row < h; row++)
  {
    for (int col = 0; col < w; col++)
    {
      if (is_safe(free_area, {row, col}, margin))
      {
        safe[row * w + col] = 1;
      }
    }
  }

  std::vector<std::vector<double>> table(n, std::vector<double>(n));
  for (int a = 0; a < n; a++)
  {
    const std::vector<double> distance = find_distances(free_area, safe, points[a]);
    for (int b = 0; b < n; b++)
    {
      table[a][b] = distance[points[b].row * w + points[b].col];
    }
  }
  return table;
}

std::vector<Cell> order_points(const nav_msgs::msg::OccupancyGrid& free_area, const std::vector<Cell>& points, double margin_m)
{
  const int n = points.size();
  if (n > MAX_TSP_POINTS)
  {
    printf("%d nokta butun siralari denemek icin cok fazla, siralanmadi\n", n);
    return points;
  }

  // 1) Mesafe tablosu
  const int margin = std::lround(margin_m / free_area.info.resolution);   // metre -> hücre
  const std::vector<std::vector<double>> table = make_distance_table(free_area, points, margin);

  // 2) Bütün sıraları dene, en kısasını sakla
  std::vector<int> order;
  for (int i = 0; i < n; i++)
  {
    order.push_back(i);
  }
  std::vector<int> best_order = order;
  double shortest = UNREACHABLE;

  bool has_next = true;
  while (has_next)
  {
    double length = 0.0;
    for (int i = 0; i + 1 < n; i++)
    {
      length += table[order[i]][order[i + 1]];
    }
    if (length < shortest)
    {
      shortest = length;
      best_order = order;
    }
    // Bir sonraki sıraya geç. order[0] = başlangıç, yerinde kalır
    has_next = std::next_permutation(order.begin() + 1, order.end());
  }
  printf("en kisa yol: %.1f m\n", shortest);

  // 3) Noktaları bu sırayla diz
  std::vector<Cell> route;
  for (int i : best_order)
  {
    route.push_back(points[i]);
  }
  return route;
}

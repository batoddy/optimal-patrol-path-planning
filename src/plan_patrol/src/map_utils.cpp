#include "plan_patrol/map_utils.hpp"

#include <cmath>
#include <cstdio>
#include <queue>

#include "nav2_map_server/map_io.hpp"

bool read_map(const std::string& yaml, nav_msgs::msg::OccupancyGrid& map)
{
  if (nav2_map_server::loadMapFromYaml(yaml, map) != nav2_map_server::LOAD_MAP_SUCCESS)
  {
    printf("Harita okunamadi: %s\n", yaml.c_str());
    return false;
  }
  printf("harita: %u x %u hucre, cozunurluk: %.3f m\n", map.info.width, map.info.height, map.info.resolution);
  return true;
}

bool in_map(const nav_msgs::msg::OccupancyGrid& map, int row, int col)
{
  const int w = map.info.width;
  const int h = map.info.height;
  return row >= 0 && row < h && col >= 0 && col < w;
}

Cell to_cell(const nav_msgs::msg::OccupancyGrid& map, double x, double y)
{
  Cell cell;
  cell.row = std::floor((y - map.info.origin.position.y) / map.info.resolution);
  cell.col = std::floor((x - map.info.origin.position.x) / map.info.resolution);
  return cell;
}

Point to_point(const nav_msgs::msg::OccupancyGrid& map, const Cell& cell)
{
  Point point;
  point.x = map.info.origin.position.x + (cell.col + 0.5) * map.info.resolution;
  point.y = map.info.origin.position.y + (cell.row + 0.5) * map.info.resolution;
  return point;
}

int flood_fill(const nav_msgs::msg::OccupancyGrid& map, const Cell& start, nav_msgs::msg::OccupancyGrid& free_area)
{
  const int w = map.info.width;

  // 1) Harita bilgilerini kopyala, bütün hücreleri kapalı (100) başlat
  free_area.header = map.header;
  free_area.info = map.info;
  free_area.data.assign(map.data.size(), 100);

  // 2) Başlangıç hücresini kuyruğa koy
  std::queue<Cell> queue;
  queue.push(start);
  int count = 0;

  // 3) Kuyruk boşalana kadar yayıl
  while (!queue.empty())
  {
    const Cell c = queue.front();
    queue.pop();

    if (in_map(map, c.row, c.col))
    {
      const int i = c.row * w + c.col;
      const bool is_free = map.data[i] == 0;
      const bool is_new = free_area.data[i] != 0;

      if (is_free && is_new)
      {
        // Hücreyi işaretle
        free_area.data[i] = 0;
        count++;

        // 4 komşusunu kuyruğa ekle
        queue.push({c.row + 1, c.col});   // yukarı
        queue.push({c.row - 1, c.col});   // aşağı
        queue.push({c.row, c.col + 1});   // sağ
        queue.push({c.row, c.col - 1});   // sol
      }
    }
  }
  return count;
}

#pragma once
#include <cmath>
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

// Lidar ışınlarının geçtiği gezilebilir hücreleri seen'de 0 (görüldü) yapar
// x, y, yaw: lidarın haritadaki konumu ve yönü
// Yeni görülen hücre sayısını döndürür
inline int mark_scan(const nav_msgs::msg::OccupancyGrid& free_area, const sensor_msgs::msg::LaserScan& scan,
  double x, double y, double yaw, nav_msgs::msg::OccupancyGrid& seen)
{
  const int w = free_area.info.width;
  const int h = free_area.info.height;
  const double res = free_area.info.resolution;
  int yeni = 0;

  for (size_t k = 0; k < scan.ranges.size(); k++)
  {
    // Işın bir şeye çarpmadıysa (inf) menzilin sonuna kadar boş demektir
    double mesafe = scan.ranges[k];
    if (std::isinf(mesafe) || mesafe > scan.range_max)
    {
      mesafe = scan.range_max;
    }

    const double aci = yaw + scan.angle_min + k * scan.angle_increment;
    bool bitti = std::isnan(mesafe) || mesafe < scan.range_min;   // bozuk ölçümü atla

    // Yarım hücrelik adımlarla ölçülen mesafeye kadar ilerle
    for (double d = 0.0; d <= mesafe && !bitti; d += res / 2)
    {
      const int row = std::floor((y + d * std::sin(aci) - free_area.info.origin.position.y) / res);
      const int col = std::floor((x + d * std::cos(aci) - free_area.info.origin.position.x) / res);
      const bool harita_icinde = row >= 0 && row < h && col >= 0 && col < w;

      if (!harita_icinde || free_area.data[row * w + col] != 0)
      {
        bitti = true;   // haritadaki duvara geldi
      }
      else if (seen.data[row * w + col] != 0)
      {
        seen.data[row * w + col] = 0;
        yeni++;
      }
    }
  }
  return yeni;
}

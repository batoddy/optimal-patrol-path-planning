#pragma once
#include <cstdio>
#include <vector>
#include "read_map.hpp"
#include "visibility.hpp"

// Sanat galerisi: evin target oranı (0 - 1) görülene kadar nokta seçer
// Her adımda en çok YENİ hücre gösteren noktayı alır
// İlk nokta robotun başlangıcıdır, oradan görülenler baştan sayılır
inline std::vector<Cell> select_points(const nav_msgs::msg::OccupancyGrid& free_area, const std::vector<Cell>& safe_points,
  const Cell& start, double range_m, double target)
{
  // 1) Her noktadan görülenleri bir kez hesapla
  std::vector<std::vector<int>> visible;
  for (const Cell& p : safe_points)
  {
    visible.push_back(find_visible(free_area, p, range_m));
  }

  // 2) Başlangıçtan görülenleri işaretle
  std::vector<char> seen(free_area.data.size(), 0);
  int gorulen = 0;
  for (int i : find_visible(free_area, start, range_m))
  {
    seen[i] = 1;
    gorulen++;
  }

  int toplam = 0;
  for (int deger : free_area.data)
  {
    if (deger == 0)
    {
      toplam++;
    }
  }

  // 3) Hedefe ulaşana kadar en iyi noktayı ekle
  std::vector<Cell> selected = {start};
  bool bulundu = true;
  while (bulundu && gorulen < target * toplam)
  {
    int en_iyi = -1;
    int en_cok = 0;
    for (size_t k = 0; k < safe_points.size(); k++)
    {
      int yeni = 0;
      for (int i : visible[k])
      {
        if (seen[i] == 0)
        {
          yeni++;
        }
      }
      if (yeni > en_cok)
      {
        en_cok = yeni;
        en_iyi = k;
      }
    }

    bulundu = en_iyi != -1;   // hiçbir nokta yeni yer göstermiyorsa dur
    if (bulundu)
    {
      selected.push_back(safe_points[en_iyi]);
      for (int i : visible[en_iyi])
      {
        seen[i] = 1;
      }
      gorulen += en_cok;

      // Seçilen noktayı haritadaki yeriyle listele
      const Cell& p = selected.back();
      const double x = free_area.info.origin.position.x + (p.col + 0.5) * free_area.info.resolution;
      const double y = free_area.info.origin.position.y + (p.row + 0.5) * free_area.info.resolution;
      printf("  %2zu: x = %6.2f  y = %6.2f   yeni: %5d hucre   toplam: %%%.1f\n",
        selected.size() - 1, x, y, en_cok, 100.0 * gorulen / toplam);
    }
  }
  return selected;
}

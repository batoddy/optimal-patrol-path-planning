#pragma once
#include "nav2_map_server/map_io.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

#include <cstdio>
#include <queue>
#include <vector>

int read_map(const char* yaml, nav_msgs::msg::OccupancyGrid& map)
{
  // 1) Haritayı oku
  if (nav2_map_server::loadMapFromYaml(yaml, map) != nav2_map_server::LOAD_MAP_SUCCESS) {
    printf("Harita okunamadi: %s\n", yaml);
    return 1;
  }

  // 2) Harita bilgileri
  const int w = map.info.width;
  const int h = map.info.height;
  printf("boyut: %d x %d, cozunurluk: %.3f m\n", w, h, map.info.resolution);

  // 3) Hücreleri tek tek gez ve say
  int bos = 0, dolu = 0, bilinmeyen = 0;
  for (int satir = 0; satir < h; satir++) 
  {
    for (int sutun = 0; sutun < w; sutun++) 
    {
      const int deger = map.data[satir * w + sutun];
      if (deger == 0) 
      {
        bos++;
      } 
      
      else if (deger == 100) 
      {
        dolu++;
      }

      else 
      {
        bilinmeyen++;   // -1
      }
    }
  }
  printf("bos: %d  dolu: %d  bilinmeyen: %d\n", bos, dolu, bilinmeyen);
  return 0;
}


struct Cell
{
  int row;
  int col;
};

// free_area'yı doldurur: ulaşılabilen hücre 0, diğerleri 100
// Ulaşılan hücre sayısını döndürür
inline int flood_fill(const nav_msgs::msg::OccupancyGrid& map, const Cell& start, nav_msgs::msg::OccupancyGrid& free_area)
{
  const int w = map.info.width;
  const int h = map.info.height;

  // 1) Harita bilgilerini kopyala, bütün hücreleri kapalı (100) başlat
  free_area.header = map.header;
  free_area.info = map.info;
  free_area.data.assign(w * h, 100);

  // 2) Başlangıç hücresini kuyruğa koy
  std::queue<Cell> kuyruk;
  kuyruk.push(start);
  int sayi = 0;

  // 3) Kuyruk boşalana kadar yayıl
  while (!kuyruk.empty())
  {
    const Cell c = kuyruk.front();
    kuyruk.pop();

    const bool harita_icinde = c.row >= 0 && c.row < h && c.col >= 0 && c.col < w;

    if (harita_icinde)
    {
      const int i = c.row * w + c.col;
      const bool bos = map.data[i] == 0;
      const bool yeni = free_area.data[i] != 0;

      if (bos && yeni)
      {
        // Hücreyi işaretle
        free_area.data[i] = 0;
        sayi++;

        // 4 komşusunu kuyruğa ekle
        kuyruk.push({c.row + 1, c.col});   // yukarı
        kuyruk.push({c.row - 1, c.col});   // aşağı
        kuyruk.push({c.row, c.col + 1});   // sağ
        kuyruk.push({c.row, c.col - 1});   // sol
      }
    }
  }

  return sayi;
}

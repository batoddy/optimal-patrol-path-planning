#pragma once
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <queue>
#include <vector>
#include "find_points.hpp"
#include "read_map.hpp"

const double ULASILAMAZ = 1e9;

// from'dan bütün hücrelere en kısa yol uzunluğu (metre)
// Flood fill gibi yayılır, her hücreye kaç metrede gelindiğini yazar
inline std::vector<double> find_distances(const nav_msgs::msg::OccupancyGrid& free_area, const std::vector<char>& safe, const Cell& from)
{
  const int w = free_area.info.width;
  const int h = free_area.info.height;
  std::vector<double> uzaklik(w * h, ULASILAMAZ);
  std::queue<Cell> kuyruk;

  uzaklik[from.row * w + from.col] = 0.0;
  kuyruk.push(from);

  while (!kuyruk.empty())
  {
    const Cell c = kuyruk.front();
    kuyruk.pop();

    // 8 komşuya bak: düz adım 1 hücre, çapraz adım 1.41 hücre
    for (int d_row = -1; d_row <= 1; d_row++)
    {
      for (int d_col = -1; d_col <= 1; d_col++)
      {
        const int row = c.row + d_row;
        const int col = c.col + d_col;
        const bool harita_icinde = row >= 0 && row < h && col >= 0 && col < w;

        if (harita_icinde && safe[row * w + col] == 1)
        {
          const double yeni = uzaklik[c.row * w + c.col] + std::hypot(d_row, d_col) * free_area.info.resolution;

          // Bu hücreye daha kısa bir yol bulduysak güncelle, komşularına tekrar baksın
          if (yeni < uzaklik[row * w + col] - 1e-6)
          {
            uzaklik[row * w + col] = yeni;
            kuyruk.push({row, col});
          }
        }
      }
    }
  }
  return uzaklik;
}

// TSP: noktaları en kısa yola göre sıralar. İlk nokta (başlangıç) sabit kalır, başa dönülmez
inline std::vector<Cell> order_points(const nav_msgs::msg::OccupancyGrid& free_area, const std::vector<Cell>& points, double margin_m)
{
  const int w = free_area.info.width;
  const int n = points.size();
  const int margin = std::lround(margin_m / free_area.info.resolution);

  if (n > 11)
  {
    printf("%d nokta butun siralari denemek icin cok fazla, siralanmadi\n", n);
    return points;
  }

  // 1) Robotun geçebileceği hücreler: duvara margin_m'den yakın olmayanlar
  std::vector<char> safe(free_area.data.size(), 0);
  for (size_t i = 0; i < safe.size(); i++)
  {
    const Cell c = {static_cast<int>(i) / w, static_cast<int>(i) % w};
    if (free_area.data[i] == 0 && is_safe(free_area, c, margin))
    {
      safe[i] = 1;
    }
  }

  // 2) Mesafe tablosu: mesafe[a][b] = a'dan b'ye yol
  std::vector<std::vector<double>> mesafe(n, std::vector<double>(n));
  for (int a = 0; a < n; a++)
  {
    const std::vector<double> uzaklik = find_distances(free_area, safe, points[a]);
    for (int b = 0; b < n; b++)
    {
      mesafe[a][b] = uzaklik[points[b].row * w + points[b].col];
    }
  }

  // 3) Bütün sıraları dene, en kısasını sakla
  std::vector<int> sira;
  for (int i = 0; i < n; i++)
  {
    sira.push_back(i);
  }
  std::vector<int> en_iyi_sira = sira;
  double en_kisa = ULASILAMAZ;

  bool devam = true;
  while (devam)
  {
    double toplam = 0.0;
    for (int i = 0; i + 1 < n; i++)
    {
      toplam += mesafe[sira[i]][sira[i + 1]];
    }
    if (toplam < en_kisa)
    {
      en_kisa = toplam;
      en_iyi_sira = sira;
    }
    // Bir sonraki sıraya geç. sira[0] = başlangıç, yerinde kalır
    devam = std::next_permutation(sira.begin() + 1, sira.end());
  }

  // 4) Noktaları bu sırayla diz
  std::vector<Cell> sirali;
  for (int i : en_iyi_sira)
  {
    sirali.push_back(points[i]);
  }
  printf("en kisa yol: %.1f m\n", en_kisa);
  return sirali;
}

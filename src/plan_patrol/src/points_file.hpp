#pragma once
#include <algorithm>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

// Haritadaki bir devriye noktası (metre)
struct Point
{
  double x;
  double y;
};

// Noktaları gezilecek sırayla CSV dosyasına yazar
inline void write_points(const std::string& dosya, const std::vector<Point>& points)
{
  std::ofstream f(dosya);
  f << "x,y\n";
  for (const Point& p : points)
  {
    f << p.x << "," << p.y << "\n";
  }
  f.close();
  if (!f)
  {
    throw std::runtime_error(dosya + " yazilamadi");
  }
}

// CSV dosyasındaki noktaları sırayla okur
inline std::vector<Point> read_points(const std::string& dosya)
{
  std::ifstream f(dosya);
  if (!f)
  {
    throw std::runtime_error(dosya + " acilamadi, once plan_patrol_node calistir");
  }

  std::vector<Point> points;
  std::string satir;
  std::getline(f, satir);   // başlık satırı: x,y
  int no = 1;
  while (std::getline(f, satir))
  {
    no++;
    if (satir.find_first_not_of(" \t\r") != std::string::npos)   // boş satırı atla
    {
      std::replace(satir.begin(), satir.end(), ',', ' ');
      std::istringstream s(satir);
      Point p;
      if (!(s >> p.x >> p.y))
      {
        throw std::runtime_error(dosya + " satir " + std::to_string(no) + " okunamadi");
      }
      points.push_back(p);
    }
  }
  return points;
}

#include "plan_patrol/points_file.hpp"

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <sstream>

bool write_points(const std::string& file, const std::vector<Point>& points)
{
  std::ofstream out(file);
  out << "x,y\n";
  for (const Point& p : points)
  {
    out << p.x << "," << p.y << "\n";
  }
  out.close();

  if (!out)
  {
    printf("Yazilamadi: %s\n", file.c_str());
    return false;
  }
  return true;
}

bool read_points(const std::string& file, std::vector<Point>& points)
{
  std::ifstream in(file);
  if (!in)
  {
    printf("Acilamadi: %s (once plan_patrol_node calistir)\n", file.c_str());
    return false;
  }

  points.clear();
  std::string line;
  std::getline(in, line);   // başlık satırı: x,y
  int line_no = 1;
  while (std::getline(in, line))
  {
    line_no++;
    const bool is_empty = line.find_first_not_of(" \t\r") == std::string::npos;
    if (!is_empty)
    {
      std::replace(line.begin(), line.end(), ',', ' ');
      std::istringstream values(line);
      Point p;
      if (!(values >> p.x >> p.y))
      {
        printf("%s: %d. satir okunamadi\n", file.c_str(), line_no);
        return false;
      }
      points.push_back(p);
    }
  }
  return true;
}

#include "plan_patrol/drawing.hpp"

#include <string>

const int SCALE = 3;   // plan resmi kaç kat büyütülsün

// Renkler BGR sırasında
const cv::Vec3b GRAY(128, 128, 128);
const cv::Vec3b WHITE(255, 255, 255);
const cv::Vec3b BLACK(0, 0, 0);
const cv::Vec3b LIGHT_BLUE(255, 220, 170);
const cv::Vec3b RED(0, 0, 255);
const cv::Vec3b GREEN(0, 150, 0);

cv::Mat draw_area(const nav_msgs::msg::OccupancyGrid& map, const nav_msgs::msg::OccupancyGrid& area)
{
  const int w = map.info.width;
  const int h = map.info.height;
  cv::Mat img(h, w, CV_8UC3);

  for (int row = 0; row < h; row++)
  {
    for (int col = 0; col < w; col++)
    {
      const int i = row * w + col;
      cv::Vec3b color = GRAY;   // bilinmeyen
      if (area.data[i] == 0)
      {
        color = LIGHT_BLUE;
      }
      else if (map.data[i] == 0)
      {
        color = WHITE;          // boş
      }
      else if (map.data[i] == 100)
      {
        color = BLACK;          // dolu
      }
      img.at<cv::Vec3b>(h - 1 - row, col) = color;   // resimde 0. satır en üstte, y'yi çevir
    }
  }
  return img;
}

// Noktaların sadece kendi hücresini boyar
static void draw_points(cv::Mat& img, const std::vector<Cell>& points, const cv::Vec3b& color)
{
  for (const Cell& p : points)
  {
    img.at<cv::Vec3b>(img.rows - 1 - p.row, p.col) = color;
  }
}

// Rotayı büyütülmüş resme numaralı daireler olarak çizer. 0 = başlangıç
static void draw_route(cv::Mat& img, const std::vector<Cell>& route)
{
  for (size_t i = 0; i < route.size(); i++)
  {
    const cv::Point center(route[i].col * SCALE + SCALE / 2, img.rows - 1 - route[i].row * SCALE - SCALE / 2);
    const cv::Scalar color = i == 0 ? cv::Scalar(0, 140, 0) : cv::Scalar(0, 0, 220);
    const int shift = i > 9 ? -12 : -6;   // yazıyı ortala

    cv::circle(img, center, 12, color, cv::FILLED, cv::LINE_AA);
    cv::putText(img, std::to_string(i), center + cv::Point(shift, 6), cv::FONT_HERSHEY_SIMPLEX, 0.6,
      cv::Scalar(255, 255, 255), 2, cv::LINE_AA);
  }
}

cv::Mat draw_plan(const nav_msgs::msg::OccupancyGrid& map, const nav_msgs::msg::OccupancyGrid& free_area,
  const std::vector<Cell>& points, const std::vector<Cell>& safe_points, const std::vector<Cell>& route)
{
  cv::Mat img = draw_area(map, free_area);
  draw_points(img, points, RED);
  draw_points(img, safe_points, GREEN);   // güvenli olanlar kırmızının üstüne
  cv::resize(img, img, cv::Size(), SCALE, SCALE, cv::INTER_NEAREST);
  draw_route(img, route);
  return img;
}

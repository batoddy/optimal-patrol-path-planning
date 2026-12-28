#pragma once
#include <vector>
#include <opencv2/opencv.hpp>
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "read_map.hpp"

// Haritayı renkli resme çevirir
inline cv::Mat draw_map(const nav_msgs::msg::OccupancyGrid & map)
{
  const int w = map.info.width;
  const int h = map.info.height;
  cv::Mat img(h, w, CV_8UC3);

  for (int satir = 0; satir < h; ++satir) {
    for (int sutun = 0; sutun < w; ++sutun) {
      const int deger = map.data[satir * w + sutun];
      cv::Vec3b renk(128, 128, 128);                      // bilinmeyen: gri
      if (deger == 0) renk = cv::Vec3b(255, 255, 255);    // boş: beyaz
      if (deger == 100) renk = cv::Vec3b(0, 0, 0);        // dolu: siyah

      img.at<cv::Vec3b>(h - 1 - satir, sutun) = renk;     // y'yi ters çevir
    }
  }
  return img;
}

// Haritayı çizer, free_area'da 0 olan (gezilebilir) hücreleri maviye boyar
inline cv::Mat paint_area(const nav_msgs::msg::OccupancyGrid& map, const nav_msgs::msg::OccupancyGrid& free_area)
{
  const int w = map.info.width;
  const int h = map.info.height;
  cv::Mat img = draw_map(map);

  for (int row = 0; row < h; row++)
  {
    for (int col = 0; col < w; col++)
    {
      if (free_area.data[row * w + col] == 0)
      {
        img.at<cv::Vec3b>(h - 1 - row, col) = cv::Vec3b(255, 220, 170);   // açık mavi (BGR)
      }
    }
  }
  return img;
}

// Noktaların sadece kendi hücresini boyar
inline void draw_points(cv::Mat& img, const std::vector<Cell>& points, const cv::Vec3b& renk)
{
  for (const Cell& p : points)
  {
    img.at<cv::Vec3b>(img.rows - 1 - p.row, p.col) = renk;
  }
}

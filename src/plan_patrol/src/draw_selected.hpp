#pragma once
#include <string>
#include <vector>
#include <opencv2/opencv.hpp>
#include "read_map.hpp"

// Seçilen noktaları numaralı daire olarak çizer. 0 = başlangıç (yeşil), diğerleri kırmızı
// kat: resmin kaç kat büyütüldüğü
inline void draw_selected(cv::Mat& img, const std::vector<Cell>& selected, int kat)
{
  for (size_t i = 0; i < selected.size(); i++)
  {
    const cv::Point merkez(selected[i].col * kat + kat / 2, img.rows - 1 - selected[i].row * kat - kat / 2);
    const cv::Scalar renk = i == 0 ? cv::Scalar(0, 140, 0) : cv::Scalar(0, 0, 220);
    const int kaydir = i > 9 ? -12 : -6;   // yazıyı ortala

    cv::circle(img, merkez, 12, renk, cv::FILLED, cv::LINE_AA);
    cv::putText(img, std::to_string(i), merkez + cv::Point(kaydir, 6), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(255, 255, 255), 2, cv::LINE_AA);
  }
}

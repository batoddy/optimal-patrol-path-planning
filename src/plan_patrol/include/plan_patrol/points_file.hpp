#pragma once
#include <string>
#include <vector>
#include "plan_patrol/map_utils.hpp"

// Noktaları gezilecek sırayla CSV dosyasına yazar, yazamazsa false döner
bool write_points(const std::string& file, const std::vector<Point>& points);

// CSV dosyasındaki noktaları sırayla okur, okuyamazsa false döner
bool read_points(const std::string& file, std::vector<Point>& points);

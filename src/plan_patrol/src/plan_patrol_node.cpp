// Devriye noktalarını haritadan hesaplar, CSV'ye yazar ve planı resim olarak kaydeder
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "rclcpp/rclcpp.hpp"

#include "plan_patrol/art_gallery.hpp"
#include "plan_patrol/candidates.hpp"
#include "plan_patrol/drawing.hpp"
#include "plan_patrol/map_utils.hpp"
#include "plan_patrol/points_file.hpp"
#include "plan_patrol/tsp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("plan_patrol_node");

  // Dosyalar
  const std::string default_map = ament_index_cpp::get_package_share_directory("plan_patrol") + "/maps/map.yaml";
  const std::string map_yaml = node->declare_parameter<std::string>("map_yaml", default_map);
  const std::string points_file = node->declare_parameter<std::string>("points", "noktalar.csv");
  const std::string image_file = node->declare_parameter<std::string>("image", "rota.png");

  // Planlama ayarları
  const double spacing = node->declare_parameter<double>("point_spacing", 0.5);    // adaylar arası mesafe (m)
  const double margin = node->declare_parameter<double>("wall_margin", 0.2);       // duvara en az mesafe (m)
  const double range = node->declare_parameter<double>("lidar_range", 3.5);        // lidar menzili (m)
  const double target = node->declare_parameter<double>("target_coverage", 0.99);  // görülmesi istenen oran

  // 1) Harita ve robotun ulaşabildiği alan. Robot haritadaki (0, 0)'dan başlar
  nav_msgs::msg::OccupancyGrid map;
  if (!read_map(map_yaml, map))
  {
    return 1;
  }
  const Cell start = to_cell(map, 0.0, 0.0);
  nav_msgs::msg::OccupancyGrid free_area;
  const int free_count = flood_fill(map, start, free_area);
  printf("gezilebilir: %d hucre\n", free_count);
  if (free_count == 0)
  {
    printf("Robotun baslangici bos alanda degil\n");
    return 1;
  }

  // 2) Aday noktalar
  const std::vector<Cell> points = find_points(free_area, start, spacing);
  const std::vector<Cell> safe_points = remove_unsafe(free_area, points, margin);
  printf("aday: %zu  guvenli: %zu\n", points.size(), safe_points.size());

  // 3) Noktaları seç (sanat galerisi) ve sırala (TSP)
  const std::vector<Cell> selected = select_points(free_area, safe_points, start, range, target);
  const std::vector<Cell> route = order_points(free_area, selected, margin);

  // 4) CSV'ye yaz. route[0] robotun başlangıcı olduğu için yazılmaz
  std::vector<Point> patrol;
  for (size_t i = 1; i < route.size(); i++)
  {
    patrol.push_back(to_point(map, route[i]));
  }
  if (!write_points(points_file, patrol))
  {
    return 1;
  }
  printf("%zu devriye noktasi yazildi: %s\n", patrol.size(), points_file.c_str());

  // 5) Resmi kaydet ve göster
  const cv::Mat img = draw_plan(map, free_area, points, safe_points, route);
  cv::imwrite(image_file, img);
  cv::imshow("Devriye rotasi", img);
  cv::waitKey(0);   // pencerede bir tuşa basılana kadar bekle

  rclcpp::shutdown();
  return 0;
}

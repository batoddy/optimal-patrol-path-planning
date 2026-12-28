#include <cstdio>

#include "rclcpp/rclcpp.hpp"
#include "draw_map.hpp"
#include "draw_selected.hpp"
#include "find_points.hpp"
#include "order_points.hpp"
#include "points_file.hpp"
#include "read_map.hpp"
#include "select_points.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("plan_patrol_node");

  // parametre adı, varsayılan değer
  const std::string map_yaml =
    node->declare_parameter<std::string>("map_yaml", "map.yaml");
  const std::string points_file =
    node->declare_parameter<std::string>("points", "noktalar.csv");

  nav_msgs::msg::OccupancyGrid map;

  read_map(map_yaml.c_str(), map);

  // Robotun başladığı hücre: haritadaki (0, 0)
  Cell start;
  start.row = (0.0 - map.info.origin.position.y) / map.info.resolution;
  start.col = (0.0 - map.info.origin.position.x) / map.info.resolution;

  // Robotun ulaşabildiği alan
  nav_msgs::msg::OccupancyGrid free_area;
  const int sayi = flood_fill(map, start, free_area);
  printf("gezilebilir: %d hucre\n", sayi);

  // Aday noktalar: 0.5 m aralıklı, duvardan en az 0.3 m uzakta
  const std::vector<Cell> points = find_points(free_area, start, 0.5);
  const std::vector<Cell> safe_points = remove_unsafe(free_area, points, 0.3);
  printf("nokta: %zu  guvenli: %zu\n", points.size(), safe_points.size());

  // Sanat galerisi: evin %99'u görülene kadar en çok yeni yer gösteren noktayı seç
  const std::vector<Cell> selected = select_points(free_area, safe_points, start, 3.5, 0.99);
  printf("secilen: %zu nokta\n", selected.size() - 1);

  // TSP: seçilen noktaları en kısa yola göre sırala. route[0] robotun başlangıcı
  const std::vector<Cell> route = order_points(free_area, selected, 0.3);

  // Hücreleri metreye çevir. Robot zaten başlangıçta olduğu için route[0] yazılmaz
  std::vector<Point> devriye;
  for (size_t i = 1; i < route.size(); i++)
  {
    Point p;
    p.x = map.info.origin.position.x + (route[i].col + 0.5) * map.info.resolution;
    p.y = map.info.origin.position.y + (route[i].row + 0.5) * map.info.resolution;
    devriye.push_back(p);
  }
  write_points(points_file, devriye);
  printf("%zu devriye noktasi yazildi: %s\n", devriye.size(), points_file.c_str());

  cv::Mat img = paint_area(map, free_area);
  draw_points(img, points, cv::Vec3b(0, 0, 255));        // elenenler kırmızı kalır
  draw_points(img, safe_points, cv::Vec3b(0, 150, 0));   // güvenliler yeşil
  cv::resize(img, img, cv::Size(), 3, 3, cv::INTER_NEAREST);   // 3 kat büyüt
  draw_selected(img, route, 3);   // numaralar gezme sırası
  cv::imwrite("rota.png", img);   // resmi kaydet
  cv::imshow("harita.png", img);
  cv::waitKey(0);   // bir tuşa basılana kadar bekle

  rclcpp::shutdown();
  return 0;
}

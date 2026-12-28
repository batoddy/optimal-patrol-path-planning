#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "draw_map.hpp"
#include "mark_scan.hpp"
#include "read_map.hpp"

class CoverageNode : public rclcpp::Node
{
public:
  CoverageNode()
  : Node("coverage_node"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    const std::string map_yaml = declare_parameter<std::string>("map_yaml", "map.yaml");
    name_ = declare_parameter<std::string>("name", "rota1");   // çıktı: rota1.csv, rota1.png

    // Eski bir kaydın üzerine yazma
    if (std::filesystem::exists(name_ + ".csv"))
    {
      throw std::runtime_error(name_ + ".csv zaten var, baska bir name ver");
    }
    if (read_map(map_yaml.c_str(), map_) != 0)
    {
      throw std::runtime_error("harita okunamadi");
    }

    // Payda: robotun ulaşabildiği hücreler. Haritadaki (0, 0)'dan yayılır
    Cell start;
    start.row = (0.0 - map_.info.origin.position.y) / map_.info.resolution;
    start.col = (0.0 - map_.info.origin.position.x) / map_.info.resolution;
    toplam_ = flood_fill(map_, start, free_area_);
    if (toplam_ == 0)
    {
      throw std::runtime_error("gezilebilir alan bulunamadi");
    }
    clear_seen();

    csv_.open(name_ + ".csv");
    csv_ << "zaman_s,mesafe_m,oran\n";

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>("scan", rclcpp::SensorDataQoS(),
      std::bind(&CoverageNode::scan_callback, this, std::placeholders::_1));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>("odom", rclcpp::SensorDataQoS(),
      std::bind(&CoverageNode::odom_callback, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(), "Hazir. Robotun konumu bekleniyor (2D Pose Estimate)");
  }

  // Kapanırken son satırı, özeti ve resmi yazar
  void save()
  {
    if (basladi_)
    {
      write_row(son_hareket_);
      printf("toplam sure: %.1f s\ntoplam mesafe: %.2f m\ngorulme orani: %%%.2f\n",
        son_hareket_ - baslangic_, mesafe_, 100.0 * gorulen_ / toplam_);
    }
    else
    {
      printf("robot hic hareket etmedi, kayit yok\n");
    }
    cv::imwrite(name_ + ".png", paint_area(map_, seen_));
  }

private:
  void clear_seen()
  {
    seen_ = free_area_;
    seen_.data.assign(free_area_.data.size(), 100);
    gorulen_ = 0;
  }

  void write_row(double zaman)
  {
    csv_ << zaman - baslangic_ << "," << mesafe_ << "," << double(gorulen_) / toplam_ << std::endl;
    son_satir_ = zaman;
  }

  // Lidar: görülen hücreleri işaretle
  void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr scan)
  {
    geometry_msgs::msg::TransformStamped tf;
    try
    {
      // Lidarın, taramanın yapıldığı andaki haritadaki yeri
      tf = tf_buffer_.lookupTransform("map", scan->header.frame_id, scan->header.stamp, rclcpp::Duration::from_seconds(0.1));
    }
    catch (const tf2::TransformException& e)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Konum yok: %s", e.what());
      return;
    }

    // Hareket başlayana kadar sadece son taramayı tut, konum düzeltilirse eskisi kalmasın
    if (!basladi_)
    {
      clear_seen();
    }

    const auto& t = tf.transform.translation;
    const auto& q = tf.transform.rotation;
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    gorulen_ += mark_scan(free_area_, *scan, t.x, t.y, yaw, seen_);
    konum_var_ = true;
  }

  // Odometri: mesafeyi biriktir, saniyede bir satır yaz
  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr odom)
  {
    const double zaman = rclcpp::Time(odom->header.stamp).seconds();
    const double x = odom->pose.pose.position.x;
    const double y = odom->pose.pose.position.y;
    const bool hareketli = std::abs(odom->twist.twist.linear.x) > 0.01 || std::abs(odom->twist.twist.angular.z) > 0.05;

    // Süre robot ilk hareket ettiğinde başlar
    if (!basladi_ && konum_var_ && hareketli)
    {
      basladi_ = true;
      baslangic_ = zaman;
      son_hareket_ = zaman;
      son_x_ = x;
      son_y_ = y;
      write_row(zaman);
      RCLCPP_INFO(get_logger(), "Kayit basladi");
    }

    if (basladi_ && hareketli)
    {
      mesafe_ += std::hypot(x - son_x_, y - son_y_);
      son_x_ = x;
      son_y_ = y;
      son_hareket_ = zaman;

      if (zaman - son_satir_ >= 1.0)
      {
        write_row(zaman);
        RCLCPP_INFO(get_logger(), "%.0f s  %.1f m  gorulen: %%%.1f", zaman - baslangic_, mesafe_, 100.0 * gorulen_ / toplam_);
      }
    }
  }

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

  nav_msgs::msg::OccupancyGrid map_, free_area_, seen_;
  std::string name_;
  std::ofstream csv_;

  int toplam_ = 0;    // gezilebilir hücre
  int gorulen_ = 0;   // görülen hücre
  bool konum_var_ = false;
  bool basladi_ = false;
  double baslangic_ = 0.0, son_hareket_ = 0.0, son_satir_ = 0.0;
  double mesafe_ = 0.0, son_x_ = 0.0, son_y_ = 0.0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try
  {
    auto node = std::make_shared<CoverageNode>();
    rclcpp::spin(node);   // Ctrl+C'ye kadar çalışır
    node->save();
  }
  catch (const std::exception& e)
  {
    printf("Hata: %s\n", e.what());
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

// Robot gezerken lidarın gördüğü alanı ölçer: süre, mesafe ve görülme oranını CSV'ye yazar
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "plan_patrol/drawing.hpp"
#include "plan_patrol/map_utils.hpp"

// Lidar ışınlarının geçtiği gezilebilir hücreleri seen'de 0 (görüldü) yapar
// x, y, yaw: lidarın haritadaki konumu ve yönü
// Yeni görülen hücre sayısını döndürür
int mark_scan(const nav_msgs::msg::OccupancyGrid& free_area, const sensor_msgs::msg::LaserScan& scan,
  double x, double y, double yaw, nav_msgs::msg::OccupancyGrid& seen)
{
  const int w = free_area.info.width;
  const double step = free_area.info.resolution / 2;   // yarım hücrelik adımlar
  int new_count = 0;

  for (size_t k = 0; k < scan.ranges.size(); k++)
  {
    // Işın bir şeye çarpmadıysa (inf) menzilin sonuna kadar boş demektir
    double distance = scan.ranges[k];
    if (std::isinf(distance) || distance > scan.range_max)
    {
      distance = scan.range_max;
    }

    const double angle = yaw + scan.angle_min + k * scan.angle_increment;
    bool blocked = std::isnan(distance) || distance < scan.range_min;   // bozuk ölçümü atla

    // Ölçülen mesafeye kadar ilerle
    for (double d = 0.0; d <= distance && !blocked; d += step)
    {
      const Cell c = to_cell(free_area, x + d * std::cos(angle), y + d * std::sin(angle));
      const int i = c.row * w + c.col;

      if (!in_map(free_area, c.row, c.col) || free_area.data[i] != 0)
      {
        blocked = true;   // haritadaki duvara geldi
      }
      else if (seen.data[i] != 0)
      {
        seen.data[i] = 0;
        new_count++;
      }
    }
  }
  return new_count;
}

class CoverageNode : public rclcpp::Node
{
public:
  CoverageNode()
  : Node("coverage_node"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_)
  {
    const std::string default_map = ament_index_cpp::get_package_share_directory("plan_patrol") + "/maps/map.yaml";
    const std::string map_yaml = declare_parameter<std::string>("map_yaml", default_map);
    name_ = declare_parameter<std::string>("name", "rota1");   // çıktı: rota1.csv, rota1.png

    // Eski bir kaydın üzerine yazma
    if (std::filesystem::exists(name_ + ".csv"))
    {
      throw std::runtime_error(name_ + ".csv zaten var, baska bir name ver");
    }
    if (!read_map(map_yaml, map_))
    {
      throw std::runtime_error("harita okunamadi");
    }

    // Payda: robotun ulaşabildiği hücreler. Haritadaki (0, 0)'dan yayılır
    total_count_ = flood_fill(map_, to_cell(map_, 0.0, 0.0), free_area_);
    if (total_count_ == 0)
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
    if (started_)
    {
      write_row(last_motion_time_);
      printf("toplam sure: %.1f s\ntoplam mesafe: %.2f m\ngorulme orani: %%%.2f\n",
        last_motion_time_ - start_time_, distance_, 100.0 * seen_ratio());
    }
    else
    {
      printf("robot hic hareket etmedi, kayit yok\n");
    }
    cv::imwrite(name_ + ".png", draw_area(map_, seen_));
  }

private:
  double seen_ratio() const
  {
    return double(seen_count_) / total_count_;
  }

  void clear_seen()
  {
    seen_ = free_area_;
    seen_.data.assign(free_area_.data.size(), 100);
    seen_count_ = 0;
  }

  void write_row(double time)
  {
    csv_ << time - start_time_ << "," << distance_ << "," << seen_ratio() << std::endl;
    last_row_time_ = time;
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
    if (!started_)
    {
      clear_seen();
    }

    const auto& t = tf.transform.translation;
    const auto& q = tf.transform.rotation;
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    seen_count_ += mark_scan(free_area_, *scan, t.x, t.y, yaw, seen_);
    has_pose_ = true;
  }

  // Odometri: mesafeyi biriktir, saniyede bir satır yaz
  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr odom)
  {
    const double time = rclcpp::Time(odom->header.stamp).seconds();
    const double x = odom->pose.pose.position.x;
    const double y = odom->pose.pose.position.y;
    const bool moving = std::abs(odom->twist.twist.linear.x) > 0.01 || std::abs(odom->twist.twist.angular.z) > 0.05;

    // Süre robot ilk hareket ettiğinde başlar
    if (!started_ && has_pose_ && moving)
    {
      started_ = true;
      start_time_ = time;
      last_motion_time_ = time;
      last_x_ = x;
      last_y_ = y;
      write_row(time);
      RCLCPP_INFO(get_logger(), "Kayit basladi");
    }

    if (started_ && moving)
    {
      distance_ += std::hypot(x - last_x_, y - last_y_);
      last_x_ = x;
      last_y_ = y;
      last_motion_time_ = time;

      if (time - last_row_time_ >= 1.0)
      {
        write_row(time);
        RCLCPP_INFO(get_logger(), "%.0f s  %.1f m  gorulen: %%%.1f", time - start_time_, distance_, 100.0 * seen_ratio());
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

  int total_count_ = 0;   // gezilebilir hücre
  int seen_count_ = 0;    // görülen hücre
  bool has_pose_ = false;
  bool started_ = false;
  double start_time_ = 0.0, last_motion_time_ = 0.0, last_row_time_ = 0.0;
  double distance_ = 0.0, last_x_ = 0.0, last_y_ = 0.0;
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

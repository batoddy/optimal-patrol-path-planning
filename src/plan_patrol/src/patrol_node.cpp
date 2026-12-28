// CSV'deki devriye noktalarını NavigateToPose ile sırayla gezdirir
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "plan_patrol/points_file.hpp"

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using namespace std::chrono_literals;

const int MAX_ATTEMPTS = 2;   // varılamayan nokta kaç kez denensin

// Ctrl+C basıldı mı? Robotu durdurabilmek için sinyali kendimiz yakalıyoruz
std::atomic<bool> stop_requested{false};

void on_ctrl_c(int)
{
  stop_requested = true;
}

// Cevap gelene kadar bekler, Ctrl+C basılırsa false döner
template<typename Future>
bool wait_for(const rclcpp::Node::SharedPtr& node, Future& future)
{
  while (rclcpp::ok() && !stop_requested)
  {
    if (rclcpp::spin_until_future_complete(node, future, 200ms) == rclcpp::FutureReturnCode::SUCCESS)
    {
      return true;
    }
  }
  return false;
}

// Robotu bir noktaya gönderir, varınca true döner
bool go_to(const rclcpp::Node::SharedPtr& node, const rclcpp_action::Client<NavigateToPose>::SharedPtr& client, const Point& p, double yaw)
{
  NavigateToPose::Goal goal;
  goal.pose.header.frame_id = "map";
  goal.pose.pose.position.x = p.x;
  goal.pose.pose.position.y = p.y;
  goal.pose.pose.orientation.z = std::sin(yaw / 2);
  goal.pose.pose.orientation.w = std::cos(yaw / 2);

  // Hedefi gönder, kabul edilmesini bekle
  auto goal_future = client->async_send_goal(goal);
  if (!wait_for(node, goal_future))
  {
    return false;
  }
  auto goal_handle = goal_future.get();
  if (!goal_handle)
  {
    RCLCPP_WARN(node->get_logger(), "Nav2 hedefi kabul etmedi");
    return false;
  }

  // Varmasını bekle
  auto result_future = client->async_get_result(goal_handle);
  if (!wait_for(node, result_future))
  {
    // Ctrl+C: robot yolda kalmasın, hedefi iptal et
    auto cancel_future = client->async_cancel_goal(goal_handle);
    rclcpp::spin_until_future_complete(node, cancel_future, 2s);
    return false;
  }
  return result_future.get().code == rclcpp_action::ResultCode::SUCCEEDED;
}

// i. noktaya varınca bakılacak yön: sonraki nokta. Son noktada geldiği yönde kalır
double find_yaw(const std::vector<Point>& patrol, size_t i)
{
  if (patrol.size() < 2)
  {
    return 0.0;
  }
  const size_t from = i + 1 < patrol.size() ? i : i - 1;
  return std::atan2(patrol[from + 1].y - patrol[from].y, patrol[from + 1].x - patrol[from].x);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_ctrl_c);
  auto node = std::make_shared<rclcpp::Node>("patrol_node");
  const std::string points_file = node->declare_parameter<std::string>("points", "noktalar.csv");

  // 1) Planlanan noktaları dosyadan oku
  std::vector<Point> patrol;
  if (!read_points(points_file, patrol))
  {
    return 1;
  }
  printf("%zu nokta okundu: %s\n", patrol.size(), points_file.c_str());

  // 2) Nav2'yi bekle
  auto client = rclcpp_action::create_client<NavigateToPose>(node, "navigate_to_pose");
  while (!stop_requested && !client->wait_for_action_server(1s))
  {
    RCLCPP_INFO(node->get_logger(), "Nav2 bekleniyor...");
  }

  // 3) Noktaları sırayla gez
  int reached_count = 0;
  for (size_t i = 0; i < patrol.size() && !stop_requested; i++)
  {
    const double yaw = find_yaw(patrol, i);
    bool reached = false;
    for (int attempt = 1; attempt <= MAX_ATTEMPTS && !reached && !stop_requested; attempt++)
    {
      RCLCPP_INFO(node->get_logger(), "Nokta %zu/%zu (%.2f, %.2f) deneme %d", i + 1, patrol.size(), patrol[i].x, patrol[i].y, attempt);
      reached = go_to(node, client, patrol[i], yaw);
    }

    if (reached)
    {
      reached_count++;
    }
    else if (!stop_requested)
    {
      RCLCPP_WARN(node->get_logger(), "Nokta %zu atlandi", i + 1);
    }
  }

  printf("%s: %d/%zu noktaya varildi\n", stop_requested ? "Durduruldu" : "Devriye bitti", reached_count, patrol.size());
  rclcpp::shutdown();
  return 0;
}

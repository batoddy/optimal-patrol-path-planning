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
#include "points_file.hpp"

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using namespace std::chrono_literals;

// Ctrl+C basıldı mı? Robotu durdurabilmek için sinyali kendimiz yakalıyoruz
std::atomic<bool> dur{false};

void ctrl_c(int)
{
  dur = true;
}

// Cevap gelene kadar bekler, Ctrl+C basılırsa false döner
template<typename Future>
bool wait_for(const rclcpp::Node::SharedPtr& node, Future& cevap)
{
  while (rclcpp::ok() && !dur)
  {
    if (rclcpp::spin_until_future_complete(node, cevap, 200ms) == rclcpp::FutureReturnCode::SUCCESS)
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
  auto kabul = client->async_send_goal(goal);
  if (!wait_for(node, kabul))
  {
    return false;
  }
  auto hedef = kabul.get();
  if (!hedef)
  {
    RCLCPP_WARN(node->get_logger(), "Nav2 hedefi kabul etmedi");
    return false;
  }

  // Varmasını bekle
  auto sonuc = client->async_get_result(hedef);
  if (!wait_for(node, sonuc))
  {
    // Ctrl+C: robot yolda kalmasın, hedefi iptal et
    auto iptal = client->async_cancel_goal(hedef);
    rclcpp::spin_until_future_complete(node, iptal, 2s);
    return false;
  }
  return sonuc.get().code == rclcpp_action::ResultCode::SUCCEEDED;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, ctrl_c);
  auto node = std::make_shared<rclcpp::Node>("patrol_node");
  const std::string dosya = node->declare_parameter<std::string>("points", "noktalar.csv");

  // 1) Planlanan noktaları dosyadan oku
  std::vector<Point> devriye;
  try
  {
    devriye = read_points(dosya);
  }
  catch (const std::exception& e)
  {
    printf("Hata: %s\n", e.what());
    return 1;
  }
  const int n = devriye.size();
  printf("%d nokta okundu: %s\n", n, dosya.c_str());

  // 2) Nav2'yi bekle
  auto client = rclcpp_action::create_client<NavigateToPose>(node, "navigate_to_pose");
  while (!dur && !client->wait_for_action_server(1s))
  {
    RCLCPP_INFO(node->get_logger(), "Nav2 bekleniyor...");
  }

  // 3) Noktaları sırayla gez
  int varilan = 0;
  for (int i = 0; i < n && !dur; i++)
  {
    // Robot vardığında bir sonraki noktaya baksın, son noktada geldiği yönde kalsın
    double yaw = 0.0;
    if (i + 1 < n)
    {
      yaw = std::atan2(devriye[i + 1].y - devriye[i].y, devriye[i + 1].x - devriye[i].x);
    }
    else if (i > 0)
    {
      yaw = std::atan2(devriye[i].y - devriye[i - 1].y, devriye[i].x - devriye[i - 1].x);
    }

    // Varamazsa bir kez daha dene
    bool vardi = false;
    for (int deneme = 1; deneme <= 2 && !vardi && !dur; deneme++)
    {
      RCLCPP_INFO(node->get_logger(), "Nokta %d/%d (%.2f, %.2f) deneme %d", i + 1, n, devriye[i].x, devriye[i].y, deneme);
      vardi = go_to(node, client, devriye[i], yaw);
    }

    if (vardi)
    {
      varilan++;
    }
    else if (!dur)
    {
      RCLCPP_WARN(node->get_logger(), "Nokta %d atlandi", i + 1);
    }
  }

  printf("%s: %d/%d noktaya varildi\n", dur ? "Durduruldu" : "Devriye bitti", varilan, n);
  rclcpp::shutdown();
  return 0;
}

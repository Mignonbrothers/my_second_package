#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "turtlesim/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "my_first_package_msgs/action/dist_turtle.hpp"

using namespace std::chrono_literals;

class DistTurtleServer : public rclcpp::Node
{
public:
  using DistTurtle = my_first_package_msgs::action::DistTurtle;
  using GoalHandleDistTurtle = rclcpp_action::ServerGoalHandle<DistTurtle>;

  DistTurtleServer() 
  : Node("dist_turtle_action_server"), total_dist_(0.0), is_first_time_(true)
  {
    // 1. 파라미터 선언 및 초기화
    this->declare_parameter("quantile_time", 0.75);
    this->declare_parameter("almost_goal_time", 0.95);

    quantile_time_ = this->get_parameter("quantile_time").as_double();
    almosts_time_ = this->get_parameter("almost_goal_time").as_double();

    RCLCPP_INFO(this->get_logger(), "quantile_time is %.2f. and almost_goal_time is %.2f", quantile_time_, almosts_time_);

    // 파라미터 변경 콜백 등록
    param_subscriber_ = this->add_on_set_parameters_callback(
      std::bind(&DistTurtleServer::parameter_callback, this, std::placeholders::_1));

    // 2. Publisher & Subscriber 생성 (하나의 노드에 통합)
    publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/turtle1/cmd_vel", 10);
    subscriber_ = this->create_subscription<turtlesim::msg::Pose>(
      "/turtle1/pose", 10, std::bind(&DistTurtleServer::pose_callback, this, std::placeholders::_1));

    // 3. Action Server 생성
    action_server_ = rclcpp_action::create_server<DistTurtle>(
      this,
      "dist_turtle",
      std::bind(&DistTurtleServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&DistTurtleServer::handle_cancel, this, std::placeholders::_1),
      std::bind(&DistTurtleServer::handle_accepted, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "Dist turtle action server is started.");
  }

private:
  double total_dist_;
  bool is_first_time_;
  turtlesim::msg::Pose current_pose_;
  turtlesim::msg::Pose previous_pose_;
  double quantile_time_;
  double almosts_time_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::Subscription<turtlesim::msg::Pose>::SharedPtr subscriber_;
  rclcpp_action::Server<DistTurtle>::SharedPtr action_server_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_subscriber_;

  // 파라미터 콜백
  rcl_interfaces::msg::SetParametersResult parameter_callback(const std::vector<rclcpp::Parameter> & parameters)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    for (const auto & param : parameters) {
      RCLCPP_INFO(this->get_logger(), "%s is changed to %s", param.get_name().c_str(), param.value_to_string().c_str());
      if (param.get_name() == "quantile_time") {
        quantile_time_ = param.as_double();
      } else if (param.get_name() == "almost_goal_time") {
        almosts_time_ = param.as_double();
      }
    }
    RCLCPP_INFO(this->get_logger(), "quantile_time is %.2f. and almost_goal_time is %.2f.", quantile_time_, almosts_time_);
    return result;
  }

  // 구독 콜백
  void pose_callback(const turtlesim::msg::Pose::SharedPtr msg)
  {
    current_pose_ = *msg;
  }

  // 거리 계산
  double calc_diff_pose()
  {
    if (is_first_time_) {
      previous_pose_ = current_pose_;
      is_first_time_ = false;
    }
    // std::hypot을 사용하면 피타고라스 정리를 깔끔하게 처리할 수 있습니다.
    double diff_dist = std::hypot(current_pose_.x - previous_pose_.x, current_pose_.y - previous_pose_.y);
    previous_pose_ = current_pose_;
    return diff_dist;
  }

  // Action: 목표 수신
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID & uuid,
    std::shared_ptr<const DistTurtle::Goal> goal)
  {
    (void)uuid;
    (void)goal;
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  // Action: 취소 요청 수신
  rclcpp_action::CancelResponse handle_cancel(
    const std::shared_ptr<GoalHandleDistTurtle> goal_handle)
  {
    (void)goal_handle;
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  // Action: 수락 후 실행 (새로운 스레드 생성)
  void handle_accepted(const std::shared_ptr<GoalHandleDistTurtle> goal_handle)
  {
    // execute 함수가 다른 콜백들을 막지 않도록 별도의 스레드로 분리합니다.
    std::thread{std::bind(&DistTurtleServer::execute, this, std::placeholders::_1), goal_handle}.detach();
  }

  // Action: 실제 작업 루프
  void execute(const std::shared_ptr<GoalHandleDistTurtle> goal_handle)
  {
    auto feedback_msg = std::make_shared<DistTurtle::Feedback>();
    auto result = std::make_shared<DistTurtle::Result>();
    auto goal = goal_handle->get_goal();

    geometry_msgs::msg::Twist msg;
    msg.linear.x = goal->linear_x;
    msg.angular.z = goal->angular_z;

    rclcpp::Rate loop_rate(100); // 파이썬의 time.sleep(0.01)과 동일 (100Hz)

    while (rclcpp::ok()) {
      // 취소 요청이 들어왔는지 확인
      if (goal_handle->is_canceling()) {
        result->result_dist = total_dist_;
        goal_handle->canceled(result);
        RCLCPP_INFO(this->get_logger(), "Goal canceled");
        return;
      }

      total_dist_ += calc_diff_pose();
      feedback_msg->remained_dist = goal->dist - total_dist_;
      goal_handle->publish_feedback(feedback_msg);
      publisher_->publish(msg);

      double tmp = std::abs(feedback_msg->remained_dist - (goal->dist * quantile_time_));

      if (tmp < 0.02) {
        RCLCPP_INFO(this->get_logger(), "The turtle passes the %.2f point. : %f", quantile_time_, tmp);
      }

      if (feedback_msg->remained_dist < 0.2) {
        break;
      }
      
      loop_rate.sleep();
    }

    if (rclcpp::ok()) {
      result->pos_x = current_pose_.x;
      result->pos_y = current_pose_.y;
      result->pos_theta = current_pose_.theta;
      result->result_dist = total_dist_;
      
      goal_handle->succeed(result);

      // 다음 목표를 위해 초기화
      total_dist_ = 0.0;
      is_first_time_ = true;
    }
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  // 단일 노드만 생성하므로 별도의 MultiThreadedExecutor 설정 없이 기본 spin을 사용합니다.
  auto node = std::make_shared<DistTurtleServer>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
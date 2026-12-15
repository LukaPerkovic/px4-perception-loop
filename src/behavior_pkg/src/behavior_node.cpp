#include <chrono>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

#include "behavior_pkg/behavior.hpp"
#include "uav_interfaces/msg/target_intent.hpp"

using namespace std::chrono_literals;

static uint8_t to_msg_state(State s)
{
  using TI = uav_interfaces::msg::TargetIntent;
  switch (s) {
    case State::SEARCH: return TI::STATE_SEARCH;
    case State::TRACK:  return TI::STATE_TRACK;
  }

  return TI::STATE_UNKNOWN;
}

static std::optional<TargetObs> find_target(
  const vision_msgs::msg::Detection2DArray& msg,
  const std::string& want_class,
  double conf_min,
  float  image_w,
  float  image_h
)
{
   for (const auto& det : msg.detections) {
    if (det.results.empty()) { continue; }
    const auto& hyp = det.results.front().hypothesis;
    
    if (hyp.class_id != want_class) { continue; }
    if (hyp.score     < conf_min) { continue; }

    return TargetObs{
      static_cast<float>(det.bbox.center.position.x),
      static_cast<float>(det.bbox.center.position.y),
      static_cast<float>(det.bbox.size_x),
      static_cast<float>(det.bbox.size_y),
      static_cast<float>(hyp.score),
      image_w,
      image_h
    };
   }
   return std::nullopt;
}


class BehaviorNode : public rclcpp::Node
{
public:
  BehaviorNode()
  : Node("behavior_node"),
    filter_(3, 5)
  {
    intent_pub_ = create_publisher<uav_interfaces::msg::TargetIntent>("target_intent", 10);
    intent_timer_ = create_wall_timer(kIntentPeriod, [this]() {publish_intent();});

    sub_ = create_subscription<vision_msgs::msg::Detection2DArray>(
      "detections",
      10,       // plain RELIABLE/VOLATILE
      [this](vision_msgs::msg::Detection2DArray::ConstSharedPtr msg) {on_detections(msg);}
    );

    RCLCPP_INFO(get_logger(), "behavior_node up");
  }

private:
  static constexpr auto kIntentPeriod = 100ms;

  void publish_intent()
  {
    uav_interfaces::msg::TargetIntent msg;
    msg.header.stamp = now();
    msg.state = to_msg_state(state_);
    msg.target_valid = to_msg_state(state_);

    if (msg.target_valid) {
      const TargetObs& t = *last_target_;
      msg.center_x       = t.center_x;
      msg.center_y       = t.center_y;
      msg.size_x         = t.size_x;
      msg.size_y         = t.size_y;
      msg.score          = t.score;
      msg.image_width    = t.image_width;
      msg.image_height   = t.image_height;
    }

    intent_pub_->publish(msg);
  }

  void on_detections(vision_msgs::msg::Detection2DArray::ConstSharedPtr msg)
  {

    const std::optional<TargetObs> found = 
    find_target(*msg, target_class_, conf_min_, image_width_, image_height_);
    if (found.has_value()) {
      last_target_ = found;
    }

    const bool  valid = found.has_value();
    const Event e     = filter_.check_validity(valid);
    const State next  = next_state(state_, e);
    
    
    if (next != state_) {
      RCLCPP_INFO(get_logger(), "state %s -> %s", to_string(state_), to_string(next));
    }
    
    state_ = next;

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "valid=%d state=%s", valid, to_string(state_)
    );
  }

  std::optional<TargetObs> last_target_ {};

  FrameFilter filter_;
  State state_ {State::SEARCH};

  double conf_min_ {0.6};
  std::string target_class_ {"0"};
  float image_width_ {640.F};
  float image_height_ {360.F};

  rclcpp::Publisher<uav_interfaces::msg::TargetIntent>::SharedPtr intent_pub_;
  rclcpp::TimerBase::SharedPtr intent_timer_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr sub_;


};


int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BehaviorNode>());
  rclcpp::shutdown();
  return 0;
}

// Gazebo Classic 11. 一个已确认的命令对应 20 个 1 ms 物理步。
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <mutex>
#include <random>
#include <sstream>

namespace gazebo {
class PlateStep final : public ModelPlugin {
  using Packet = std_msgs::msg::Float64MultiArray;
  using SixPairs = std::array<double,12>;
  physics::WorldPtr world_;
  physics::LinkPtr plate_;
  std::array<physics::JointPtr,12> joints_;
  SixPairs q0_{}, torque_{};
  std::mutex torque_mutex_;
  gazebo_ros::Node::SharedPtr node_;
  rclcpp::Publisher<Packet>::SharedPtr feedback_;
  rclcpp::Subscription<Packet>::SharedPtr command_;
  rclcpp::TimerBase::SharedPtr heartbeat_;
  event::ConnectionPtr before_step_;
  Packet cached_;
  unsigned int sequence_ = 0;
  const unsigned int session_ = std::random_device{}();

  Packet measure() const {
    Packet state;
    auto &v = state.data;
    v = {double(session_), double(sequence_), world_->SimTime().Double()};
    for (size_t i=0; i<12; ++i) v.push_back(q0_[i]+joints_[i]->Position(0));
    for (const auto &j : joints_) v.push_back(j->GetVelocity(0));
    const auto pose = plate_->WorldPose();
    const auto p = pose.Pos();
    const auto r = pose.Rot();
    const auto vel = plate_->WorldLinearVel();
    const auto omega = plate_->WorldAngularVel();
    v.insert(v.end(), {p.X(),p.Y(),p.Z(),r.W(),r.X(),r.Y(),r.Z(),
                        vel.X(),vel.Y(),vel.Z(),omega.X(),omega.Y(),omega.Z()});
    v.insert(v.end(),torque_.begin(),torque_.end());
    return state;
  }

  void apply() {
    std::lock_guard<std::mutex> lock(torque_mutex_);
    for (size_t i=0; i<12; ++i) joints_[i]->SetForce(0,torque_[i]);
  }

  void onCommand(const Packet::SharedPtr msg) {
    const auto &v = msg->data;
    if (v.size()!=14 || v[0]!=session_ || v[1]!=sequence_+1) return;
    if (!world_->IsPaused() || std::abs(world_->SimTime().Double()-.02*sequence_)>1e-8) {
      RCLCPP_ERROR(node_->get_logger(),"World clock changed externally; restart the experiment.");
      return;
    }
    for (size_t i=0; i<12; ++i) {
      const double u=v[2+i], limit=i%6<3 ? 150.0 : 28.0;
      if (!std::isfinite(u) || std::abs(u)>limit+1e-6 ||
          (sequence_ && std::abs(u-torque_[i])>.36+1e-6)) {
        RCLCPP_ERROR(node_->get_logger(),"Invalid effort or slew at axis %zu",i+1);
        return;
      }
    }
    {
      std::lock_guard<std::mutex> lock(torque_mutex_);
      std::copy(v.begin()+2,v.end(),torque_.begin());
    }
    // ROS 回调线程等待；Gazebo 物理线程在每个子步重施相同的力矩。
    world_->Step(20);
    ++sequence_;
    cached_=measure();
    feedback_->publish(cached_);
  }

public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    world_=model->GetWorld();
    plate_=model->GetLink("plate");
    if (!plate_ || !world_->IsPaused() || !sdf->HasElement("q0") ||
        std::abs(world_->Physics()->GetMaxStepSize()-.001)>1e-12)
      gzthrow("Expected a paused plate32 world with a 1 ms physics step");
    std::istringstream input(sdf->Get<std::string>("q0"));
    for (size_t i=0; i<12; ++i) {
      const std::string side=i<6 ? "left" : "right";
      joints_[i]=model->GetJoint(side+"_joint"+std::to_string(i%6+1));
      if (!joints_[i] || !(input>>q0_[i])) gzthrow("Missing arm joint or q0");
    }
    node_=gazebo_ros::Node::Get(sdf);
    feedback_=node_->create_publisher<Packet>("/plate32/state",1);
    before_step_=event::Events::ConnectWorldUpdateBegin(std::bind(&PlateStep::apply,this));
    cached_=measure();
    command_=node_->create_subscription<Packet>("/plate32/command",1,
        std::bind(&PlateStep::onCommand,this,std::placeholders::_1));
    // 初始状态及末次回执按墙钟重发。相同序号的重发命令不会再次推进物理。
    heartbeat_=node_->create_wall_timer(std::chrono::milliseconds(200),
        [this](){feedback_->publish(cached_);});
    RCLCPP_INFO(node_->get_logger(),"Ready: paused, session %u, 20 x 1 ms per command",session_);
  }
};
GZ_REGISTER_MODEL_PLUGIN(PlateStep)
}  // namespace gazebo

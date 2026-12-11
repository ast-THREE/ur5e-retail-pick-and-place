// Attach a carton with a fixed joint when the cup reaches a valid seal pose.
#include <cmath>
#include <deque>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>

#include <gz/common/Console.hh>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/World.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace wipro
{
class SuctionSystem final : public gz::sim::System,
                            public gz::sim::ISystemConfigure,
                            public gz::sim::ISystemPreUpdate
{
 public:
  void Configure(const gz::sim::Entity &world,
                 const std::shared_ptr<const sdf::Element> &sdf,
                 gz::sim::EntityComponentManager &,
                 gz::sim::EventManager &) override
  {
    world_ = world;
    auto config = sdf->Clone();
    tip_offset_ = config->Get<double>("tip_offset_m");
    cup_radius_ = config->Get<double>("radius_m");
    max_gap_ = config->Get<double>("max_gap_m");
    max_penetration_ = config->Get<double>("max_penetration_m");
    min_alignment_ = config->Get<double>("min_normal_alignment");
    if (config->HasElement("product"))
    {
      for (auto product = config->GetElement("product"); product;
           product = product->GetNextElement("product"))
      {
        half_sizes_.emplace(product->Get<std::string>("id"),
                            product->Get<gz::math::Vector3d>("size") * 0.5);
      }
    }
    response_ = transport_.Advertise<gz::msgs::StringMsg>("/cell/suction/state");
    if (!transport_.Subscribe("/cell/suction/command", &SuctionSystem::OnCommand, this))
    {
      gzerr << "Could not subscribe to suction commands\n";
    }
  }

  void PreUpdate(const gz::sim::UpdateInfo &info,
                 gz::sim::EntityComponentManager &ecm) override
  {
    std::deque<std::string> pending;
    {
      // Transport callbacks queue commands; physics changes happen on this thread.
      std::lock_guard<std::mutex> lock(command_mutex_);
      pending.swap(commands_);
    }
    for (const auto &raw : pending)
    {
      std::istringstream input(raw);
      std::string token, operation, item, extra;
      if (!(input >> token >> operation >> item) || (input >> extra))
      {
        continue;
      }
      if (token == previous_token_)
      {
        // A retry receives the same answer without repeating the operation.
        Publish(previous_response_);
        continue;
      }
      // Answer during pause so a timed-out command cannot act on resume.
      if (info.paused && (operation == "attach" || operation == "release"))
      {
        Reply(token, false, "simulation_paused");
      }
      else if (operation == "attach")
      {
        Attach(token, item, ecm);
      }
      else if (operation == "release")
      {
        Release(token, item, ecm);
      }
      else if (operation == "status")
      {
        Reply(token, true, "ready");
      }
      else
      {
        Reply(token, false, "unknown_operation");
      }
    }
  }

 private:
  void OnCommand(const gz::msgs::StringMsg &message)
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    if (message.data().size() <= 160 && commands_.size() < 16)
    {
      commands_.push_back(message.data());
    }
  }

  void Attach(const std::string &token, const std::string &item,
              gz::sim::EntityComponentManager &ecm)
  {
    if (!held_.empty())
    {
      Reply(token, false, "cup_occupied");
      return;
    }
    const auto dimensions = half_sizes_.find(item);
    if (dimensions == half_sizes_.end())
    {
      Reply(token, false, "unknown_product");
      return;
    }

    const gz::sim::World world(world_);
    const gz::sim::Model arm(world.ModelByName(ecm, "ur"));
    const gz::sim::Model carton(world.ModelByName(ecm, item));
    const auto cup = arm.LinkByName(ecm, "wipro_suction_cup");
    const auto body = carton.LinkByName(ecm, "body");
    if (cup == gz::sim::kNullEntity || body == gz::sim::kNullEntity)
    {
      Reply(token, false, "missing_simulation_link");
      return;
    }

    const auto cup_pose = gz::sim::worldPose(cup, ecm);
    const auto carton_pose = gz::sim::worldPose(body, ecm);
    const auto axis = cup_pose.Rot().RotateVector(gz::math::Vector3d::UnitZ);
    const auto tip = cup_pose.Pos() + tip_offset_ * axis;
    const auto tip_local = carton_pose.Rot().RotateVectorReverse(tip - carton_pose.Pos());
    const auto axis_local = carton_pose.Rot().RotateVectorReverse(axis);
    const auto half = dimensions->second;
    // In the carton frame, the front face is X = -half.X(). The cup points +X.
    const double gap = -half.X() - tip_local.X();
    if (gap < -max_penetration_ || gap > max_gap_)
    {
      Reply(token, false, "seal_gap_out_of_range");
      return;
    }
    if (axis_local.X() < min_alignment_)
    {
      Reply(token, false, "seal_axis_misaligned");
      return;
    }
    if (std::abs(tip_local.Y()) + cup_radius_ > half.Y() ||
        std::abs(tip_local.Z()) + cup_radius_ > half.Z())
    {
      Reply(token, false, "rim_outside_front_face");
      return;
    }

    // The physics engine creates the constraint at the current relative pose.
    joint_ = ecm.CreateEntity();
    ecm.CreateComponent(joint_, gz::sim::components::DetachableJoint({cup, body, "fixed"}));
    held_ = item;
    Reply(token, true, "attached");
  }

  void Release(const std::string &token, const std::string &item,
               gz::sim::EntityComponentManager &ecm)
  {
    if (held_ != item || joint_ == gz::sim::kNullEntity)
    {
      Reply(token, false, "product_not_held");
      return;
    }
    ecm.RequestRemoveEntity(joint_);
    joint_ = gz::sim::kNullEntity;
    held_.clear();
    Reply(token, true, "released");
  }

  void Reply(const std::string &token, bool ok, const std::string &reason)
  {
    previous_token_ = token;
    previous_response_ = token + (ok ? " ok " : " rejected ") +
        (held_.empty() ? "-" : held_) + " " + reason;
    Publish(previous_response_);
  }

  void Publish(const std::string &value)
  {
    gz::msgs::StringMsg message;
    message.set_data(value);
    response_.Publish(message);
  }

  gz::sim::Entity world_{gz::sim::kNullEntity};
  gz::sim::Entity joint_{gz::sim::kNullEntity};
  double tip_offset_{0.0};
  double cup_radius_{0.0};
  double max_gap_{0.0};
  double max_penetration_{0.0};
  double min_alignment_{1.0};
  std::unordered_map<std::string, gz::math::Vector3d> half_sizes_;
  std::string held_;
  std::string previous_token_;
  std::string previous_response_;
  std::mutex command_mutex_;
  std::deque<std::string> commands_;
  gz::transport::Node transport_;
  gz::transport::Node::Publisher response_;
};
}  // namespace wipro

GZ_ADD_PLUGIN(wipro::SuctionSystem, gz::sim::System,
              gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(wipro::SuctionSystem, "wipro::SuctionSystem")

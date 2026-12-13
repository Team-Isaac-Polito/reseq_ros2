// Gazebo system plugin: torque on/off for position-controlled joints (S2/S3 switches).
// Torque off adds a zero force command, which makes Gazebo skip the gz_ros2_control
// velocity command (passive joint); torque on removes it.
// Topic per joint: /model/<model>/joint/<joint>/torque_enable (gz.msgs.Boolean).

#include <atomic>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/transport/Node.hh>

namespace reseq_sim
{

class JointTorqueSwitch
  : public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const gz::sim::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm, gz::sim::EventManager &) override
  {
    model_ = gz::sim::Model(entity);
    if (!model_.Valid(ecm)) {
      gzerr << "JointTorqueSwitch must be attached to a model" << std::endl;
      return;
    }
    const std::string model_name = model_.Name(ecm);

    auto element = sdf->Clone();
    for (auto joint_elem = element->FindElement("joint"); joint_elem;
      joint_elem = joint_elem->GetNextElement("joint"))
    {
      auto joint = std::make_shared<Joint>();
      joint->name = joint_elem->Get<std::string>();
      const std::string topic =
        "/model/" + model_name + "/joint/" + joint->name + "/torque_enable";
      std::function<void(const gz::msgs::Boolean &)> callback =
        [joint](const gz::msgs::Boolean & msg) {joint->enabled = msg.data();};
      if (!node_.Subscribe(topic, callback)) {
        gzerr << "JointTorqueSwitch: cannot subscribe to " << topic << std::endl;
        continue;
      }
      gzmsg << "JointTorqueSwitch: " << joint->name << " torque on, switched by " << topic <<
        std::endl;
      joints_.push_back(joint);
    }
  }

  void PreUpdate(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager & ecm) override
  {
    for (auto & joint : joints_) {
      if (joint->entity == gz::sim::kNullEntity) {
        joint->entity = model_.JointByName(ecm, joint->name);
        if (joint->entity == gz::sim::kNullEntity) {
          continue;
        }
      }
      const bool enabled = joint->enabled;
      if (enabled != joint->applied) {
        gzmsg << "JointTorqueSwitch: " << joint->name << " torque " << (enabled ? "on" : "off") <<
          std::endl;
        joint->applied = enabled;
      }

      auto force = ecm.Component<gz::sim::components::JointForceCmd>(joint->entity);
      if (enabled) {
        if (force) {
          ecm.RemoveComponent<gz::sim::components::JointForceCmd>(joint->entity);
        }
      } else if (!force) {
        ecm.CreateComponent(joint->entity, gz::sim::components::JointForceCmd({0.0}));
      } else {
        force->Data() = {0.0};
      }
    }
  }

private:
  struct Joint
  {
    std::string name;
    gz::sim::Entity entity{gz::sim::kNullEntity};
    std::atomic<bool> enabled{true};  // set by the transport thread
    bool applied{true};
  };

  gz::sim::Model model_{gz::sim::kNullEntity};
  gz::transport::Node node_;
  std::vector<std::shared_ptr<Joint>> joints_;
};

}  // namespace reseq_sim

GZ_ADD_PLUGIN(
  reseq_sim::JointTorqueSwitch, gz::sim::System,
  reseq_sim::JointTorqueSwitch::ISystemConfigure,
  reseq_sim::JointTorqueSwitch::ISystemPreUpdate)

#ifndef GZ_DOUBLE_V_BRIDGE_DOUBLE_V_BRIDGE_HH_
#define GZ_DOUBLE_V_BRIDGE_DOUBLE_V_BRIDGE_HH_

#include <atomic>
#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/double_v.pb.h>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>
#include <memory>
#include <sdf/Element.hh>
#include <string>
#include <vector>

// `gz` inside this namespace names `pendarlab::plugin::gz`, not Gazebo, so
// Gazebo types are spelled with a leading `::` throughout.
namespace pendarlab::plugin::gz
{
  /// \brief Bridge between a gz::msgs::Double_V actuator command stream and
  /// Gazebo actuator consumers.
  ///
  /// The system subscribes to `<model>/<input_subtopic>` as a
  /// gz::msgs::Double_V, applies a per-channel scale and offset, publishes the
  /// scaled velocity channels as a gz::msgs::Actuators message on
  /// `<model>/<output_subtopic>`, and publishes one gz::msgs::Double per
  /// configured position channel on `/model/<model>/servo_<i>`.
  ///
  /// The class is registered as `pendarlab::plugin::gz::DoubleVBridge` and is
  /// built into `libpendarlab-gz_double_v_bridge.so`.
  class DoubleVBridge : public ::gz::sim::System, public ::gz::sim::ISystemConfigure
  {
    /// \brief Constructor.
  public:
    DoubleVBridge();

    /// \brief Destructor.
  public:
    ~DoubleVBridge() override = default;

    // Documentation inherited from the gz::sim::ISystemConfigure interface.
  public:
    void Configure(const ::gz::sim::Entity& _entity, const std::shared_ptr<const sdf::Element>& _sdf,
                   ::gz::sim::EntityComponentManager& _ecm, ::gz::sim::EventManager& _eventMgr) override;

    /// \brief Handle one incoming Double_V actuator command.
    /// \param[in] _msg Normalized actuator command channels.
  private:
    void onDoubleV(const ::gz::msgs::Double_V& _msg);

    /// \brief Transport node used for the subscriptions and publications.
  private:
    ::gz::transport::Node node;

    /// \brief Publisher for the scaled velocity channels.
  private:
    ::gz::transport::Node::Publisher actuatorPub;

    /// \brief Publishers for the position channels, one per pos_cmd_map entry.
  private:
    std::vector<::gz::transport::Node::Publisher> servoPubs;

    /// \brief Per-input-channel scale factors. Missing entries default to 1.0.
  private:
    std::vector<double> scale;

    /// \brief Per-input-channel offsets. Missing entries default to 0.0.
  private:
    std::vector<double> offset;

    /// \brief Input channel feeding each Actuators.velocity slot.
  private:
    std::vector<int> velCmdMap;

    /// \brief Input channel feeding each `/model/<model>/servo_<i>` topic.
  private:
    std::vector<int> posCmdMap;

    /// \brief Fully resolved input topic.
  private:
    std::string inputTopic;

    /// \brief Fully resolved output topic.
  private:
    std::string outputTopic;

    /// \brief Guards the one-shot warning for out-of-range velocity channels.
  private:
    std::atomic<bool> velocityRangeWarned{ false };

    /// \brief Guards the one-shot warning for out-of-range position channels.
  private:
    std::atomic<bool> positionRangeWarned{ false };
  };
} // namespace pendarlab::plugin::gz

#endif

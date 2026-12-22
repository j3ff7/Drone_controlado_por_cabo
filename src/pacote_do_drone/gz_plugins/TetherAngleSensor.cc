#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <gz/msgs/double.pb.h>
#include <gz/msgs/vector3d.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/transport/Node.hh>
#include <geometry_msgs/msg/vector3.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sdf/Element.hh>
#include <std_msgs/msg/float64.hpp>

#include "TetherGeometry.hh"

namespace drone_cabo
{
class TetherAngleSensor:
    public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPostUpdate
{
  public: void Configure(
      const gz::sim::Entity &_entity,
      const std::shared_ptr<const sdf::Element> &_sdf,
      gz::sim::EntityComponentManager &,
      gz::sim::EventManager &) override
  {
    this->modelEntity = _entity;
    this->droneLinkName = this->Read<std::string>(
        _sdf, "drone_link", "base_link");
    this->segmentPrefix = this->Read<std::string>(
        _sdf, "segment_prefix", "segment_");
    this->segmentCount = this->Read<int>(_sdf, "segment_count", 50);
    this->tangentWindow = this->Read<double>(
        _sdf, "tangent_window", 0.15);
    this->tangentSamples = this->Read<int>(
        _sdf, "tangent_samples", 7);
    this->updateRate = this->Read<double>(_sdf, "update_rate", 50.0);

    this->tHatWorldPub = this->gzNode.Advertise<gz::msgs::Vector3d>(
        "/cabo/drone/t_hat_world");
    this->tHatBodyPub = this->gzNode.Advertise<gz::msgs::Vector3d>(
        "/cabo/drone/t_hat_body");
    this->anglesBodyPub = this->gzNode.Advertise<gz::msgs::Vector3d>(
        "/cabo/drone/angles_body");
    this->anglesWorldPub = this->gzNode.Advertise<gz::msgs::Vector3d>(
        "/cabo/drone/angles_world");
    this->droneRpyPub = this->gzNode.Advertise<gz::msgs::Vector3d>(
        "/cabo/drone/rpy");
    this->statusPub = this->gzNode.Advertise<gz::msgs::Vector3d>(
        "/cabo/drone/sensor_status");
    this->azimuthBodyPub = this->gzNode.Advertise<gz::msgs::Double>(
        "/cabo/drone/azimuth_body");
    this->elevationBodyPub = this->gzNode.Advertise<gz::msgs::Double>(
        "/cabo/drone/elevation_body");
    this->azimuthWorldPub = this->gzNode.Advertise<gz::msgs::Double>(
        "/cabo/drone/azimuth_world");
    this->elevationWorldPub = this->gzNode.Advertise<gz::msgs::Double>(
        "/cabo/drone/elevation_world");

    if (!rclcpp::ok())
    {
      int argc = 0;
      rclcpp::init(argc, nullptr);
    }
    this->rosNode = std::make_shared<rclcpp::Node>("tether_angle_sensor");
    this->rosTHatWorldPub = this->rosNode->create_publisher<geometry_msgs::msg::Vector3>(
        "/cabo/drone/t_hat_world", 10);
    this->rosTHatBodyPub = this->rosNode->create_publisher<geometry_msgs::msg::Vector3>(
        "/cabo/drone/t_hat_body", 10);
    this->rosAnglesBodyPub = this->rosNode->create_publisher<geometry_msgs::msg::Vector3>(
        "/cabo/drone/angles_body", 10);
    this->rosAnglesWorldPub = this->rosNode->create_publisher<geometry_msgs::msg::Vector3>(
        "/cabo/drone/angles_world", 10);
    this->rosRpyPub = this->rosNode->create_publisher<geometry_msgs::msg::Vector3>(
        "/cabo/drone/rpy", 10);
    this->rosStatusPub = this->rosNode->create_publisher<geometry_msgs::msg::Vector3>(
        "/cabo/drone/sensor_status", 10);
    this->rosAzimuthBodyPub = this->rosNode->create_publisher<std_msgs::msg::Float64>(
        "/cabo/drone/azimuth_body", 10);
    this->rosElevationBodyPub = this->rosNode->create_publisher<std_msgs::msg::Float64>(
        "/cabo/drone/elevation_body", 10);
    this->rosAzimuthWorldPub = this->rosNode->create_publisher<std_msgs::msg::Float64>(
        "/cabo/drone/azimuth_world", 10);
    this->rosElevationWorldPub = this->rosNode->create_publisher<std_msgs::msg::Float64>(
        "/cabo/drone/elevation_world", 10);
  }

  public: void PostUpdate(
      const gz::sim::UpdateInfo &_info,
      const gz::sim::EntityComponentManager &_ecm) override
  {
    if (_info.paused || !this->ShouldPublish(_info.simTime))
      return;

    if (!this->resolved && !this->ResolveLinks(_ecm))
    {
      this->PublishStatus(0.0, 0.0, false);
      return;
    }

    std::vector<gz::math::Vector3d> points;
    points.reserve(this->segmentEntities.size());
    for (const auto entity : this->segmentEntities)
      points.push_back(gz::sim::worldPose(entity, _ecm).Pos());

    const auto estimate = geometry::SmoothedTangent(
        points, this->tangentWindow, this->tangentSamples);
    if (!estimate.valid)
    {
      this->PublishStatus(estimate.window, points.size(), false);
      return;
    }

    const auto dronePose = gz::sim::worldPose(this->droneEntity, _ecm);
    // The cable links are ordered from drone to anchor. Alpha_d / beta_d use
    // the opposite orientation: local cable tangent pointing into the drone.
    const auto tangentWorld = -estimate.direction;
    const auto tangentBody = geometry::WorldToBody(
        dronePose.Rot(), tangentWorld);
    const auto anglesWorld = geometry::AzimuthElevationDeg(tangentWorld);
    const auto anglesBody = geometry::AzimuthElevationDeg(tangentBody);
    const auto rpy = dronePose.Rot().Euler() * (180.0 / M_PI);

    this->PublishVector(this->tHatWorldPub, tangentWorld);
    this->PublishVector(this->tHatBodyPub, tangentBody);
    this->PublishVector(this->anglesBodyPub, anglesBody);
    this->PublishVector(this->anglesWorldPub, anglesWorld);
    this->PublishVector(this->droneRpyPub, rpy);
    this->PublishDouble(this->azimuthBodyPub, anglesBody.X());
    this->PublishDouble(this->elevationBodyPub, anglesBody.Y());
    this->PublishDouble(this->azimuthWorldPub, anglesWorld.X());
    this->PublishDouble(this->elevationWorldPub, anglesWorld.Y());
    this->PublishStatus(estimate.window, points.size(), true);
    this->rosTHatWorldPub->publish(this->RosVector(tangentWorld));
    this->rosTHatBodyPub->publish(this->RosVector(tangentBody));
    this->rosAnglesBodyPub->publish(this->RosVector(anglesBody));
    this->rosAnglesWorldPub->publish(this->RosVector(anglesWorld));
    this->rosRpyPub->publish(this->RosVector(rpy));
    this->rosStatusPub->publish(this->RosVector(
        gz::math::Vector3d(estimate.window, points.size(), 1.0)));
    this->rosAzimuthBodyPub->publish(this->RosDouble(anglesBody.X()));
    this->rosElevationBodyPub->publish(this->RosDouble(anglesBody.Y()));
    this->rosAzimuthWorldPub->publish(this->RosDouble(anglesWorld.X()));
    this->rosElevationWorldPub->publish(this->RosDouble(anglesWorld.Y()));
  }

  private: bool ResolveLinks(
      const gz::sim::EntityComponentManager &_ecm)
  {
    this->droneEntity = this->DirectLink(_ecm, this->droneLinkName);
    if (this->droneEntity == gz::sim::kNullEntity)
      return false;

    this->segmentEntities.clear();
    for (int index = 1; index <= this->segmentCount; ++index)
    {
      const auto entity = this->DirectLink(
          _ecm, this->segmentPrefix + std::to_string(index));
      if (entity == gz::sim::kNullEntity)
        break;
      this->segmentEntities.push_back(entity);
    }
    this->resolved = this->segmentEntities.size() >= 2;
    return this->resolved;
  }

  private: gz::sim::Entity DirectLink(
      const gz::sim::EntityComponentManager &_ecm,
      const std::string &_name) const
  {
    const auto entities = _ecm.EntitiesByComponents(
        gz::sim::components::Link(),
        gz::sim::components::Name(_name),
        gz::sim::components::ParentEntity(this->modelEntity));
    if (entities.empty())
      return gz::sim::kNullEntity;
    return *entities.begin();
  }

  private: bool ShouldPublish(const std::chrono::steady_clock::duration &_time)
  {
    if (this->updateRate <= 0.0)
      return true;
    const auto period = std::chrono::duration<double>(1.0 / this->updateRate);
    if (this->lastPublish.count() != 0 && _time - this->lastPublish < period)
      return false;
    this->lastPublish = _time;
    return true;
  }

  private: void PublishStatus(double _window, double _points, bool _valid)
  {
    gz::msgs::Vector3d message;
    message.set_x(_window);
    message.set_y(_points);
    message.set_z(_valid ? 1.0 : 0.0);
    this->statusPub.Publish(message);
  }

  private: static void PublishVector(
      gz::transport::Node::Publisher &_publisher,
      const gz::math::Vector3d &_value)
  {
    gz::msgs::Vector3d message;
    message.set_x(_value.X());
    message.set_y(_value.Y());
    message.set_z(_value.Z());
    _publisher.Publish(message);
  }

  private: static void PublishDouble(
      gz::transport::Node::Publisher &_publisher, double _value)
  {
    gz::msgs::Double message;
    message.set_data(_value);
    _publisher.Publish(message);
  }

  private: static geometry_msgs::msg::Vector3 RosVector(
      const gz::math::Vector3d &_value)
  {
    geometry_msgs::msg::Vector3 message;
    message.x = _value.X();
    message.y = _value.Y();
    message.z = _value.Z();
    return message;
  }

  private: static std_msgs::msg::Float64 RosDouble(double _value)
  {
    std_msgs::msg::Float64 message;
    message.data = _value;
    return message;
  }

  private: template<typename T>
  T Read(
      const std::shared_ptr<const sdf::Element> &_sdf,
      const std::string &_name,
      const T &_default) const
  {
    if (!_sdf->HasElement(_name))
      return _default;
    return _sdf->Get<T>(_name);
  }

  private: gz::sim::Entity modelEntity{gz::sim::kNullEntity};
  private: gz::sim::Entity droneEntity{gz::sim::kNullEntity};
  private: std::vector<gz::sim::Entity> segmentEntities;
  private: std::string droneLinkName{"base_link"};
  private: std::string segmentPrefix{"segment_"};
  private: int segmentCount{50};
  private: double tangentWindow{0.15};
  private: int tangentSamples{7};
  private: double updateRate{50.0};
  private: bool resolved{false};
  private: std::chrono::steady_clock::duration lastPublish{0};
  private: gz::transport::Node gzNode;
  private: std::shared_ptr<rclcpp::Node> rosNode;
  private: gz::transport::Node::Publisher tHatWorldPub;
  private: gz::transport::Node::Publisher tHatBodyPub;
  private: gz::transport::Node::Publisher anglesBodyPub;
  private: gz::transport::Node::Publisher anglesWorldPub;
  private: gz::transport::Node::Publisher droneRpyPub;
  private: gz::transport::Node::Publisher statusPub;
  private: gz::transport::Node::Publisher azimuthBodyPub;
  private: gz::transport::Node::Publisher elevationBodyPub;
  private: gz::transport::Node::Publisher azimuthWorldPub;
  private: gz::transport::Node::Publisher elevationWorldPub;
  private: rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr rosTHatWorldPub;
  private: rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr rosTHatBodyPub;
  private: rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr rosAnglesBodyPub;
  private: rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr rosAnglesWorldPub;
  private: rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr rosRpyPub;
  private: rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr rosStatusPub;
  private: rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr rosAzimuthBodyPub;
  private: rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr rosElevationBodyPub;
  private: rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr rosAzimuthWorldPub;
  private: rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr rosElevationWorldPub;
};
}  // namespace drone_cabo

GZ_ADD_PLUGIN(
    drone_cabo::TetherAngleSensor,
    gz::sim::System,
    drone_cabo::TetherAngleSensor::ISystemConfigure,
    drone_cabo::TetherAngleSensor::ISystemPostUpdate)

GZ_ADD_PLUGIN_ALIAS(
    drone_cabo::TetherAngleSensor,
    "drone_cabo::TetherAngleSensor")

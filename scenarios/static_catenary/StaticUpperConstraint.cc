#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <gz/math/Vector3.hh>
#include <gz/msgs/vector3d.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace static_catenary
{
class StaticUpperConstraint:
    public gz::sim::System,
    public gz::sim::ISystemConfigure,
    public gz::sim::ISystemPreUpdate
{
  public: void Configure(
      const gz::sim::Entity &,
      const std::shared_ptr<const sdf::Element> &_sdf,
      gz::sim::EntityComponentManager &,
      gz::sim::EventManager &) override
  {
    this->linkName = this->Read<std::string>(_sdf, "link", "ponta_cabo");
    this->target = this->Read<gz::math::Vector3d>(
        _sdf, "target", gz::math::Vector3d(0, 1.5, 2.0));
    this->initialTarget = this->Read<gz::math::Vector3d>(
        _sdf, "initial_target", gz::math::Vector3d(2.3, 0, 0.2));
    this->rampDuration = this->Read<double>(_sdf, "ramp_duration", 20.0);
    this->stiffness = this->Read<double>(_sdf, "stiffness", 200.0);
    this->damping = this->Read<double>(_sdf, "damping", 4.0);
    this->maxForce = this->Read<double>(_sdf, "max_force", 12.0);
    this->statsPub = this->node.Advertise<gz::msgs::Vector3d>(
        "/static_catenary/upper_constraint");
  }

  public: void PreUpdate(
      const gz::sim::UpdateInfo &_info,
      gz::sim::EntityComponentManager &_ecm) override
  {
    if (_info.paused)
      return;
    if (!this->ResolveLink(_ecm))
      return;

    auto pose = this->link.WorldPose(_ecm);
    auto velocity = this->link.WorldLinearVelocity(_ecm);
    if (!pose || !velocity)
      return;

    const double seconds = std::chrono::duration<double>(_info.simTime).count();
    const double u = std::clamp(seconds / std::max(this->rampDuration, 1e-6), 0.0, 1.0);
    const double blend = u * u * (3.0 - 2.0 * u);
    const gz::math::Vector3d activeTarget =
        this->initialTarget + blend * (this->target - this->initialTarget);
    const gz::math::Vector3d error = pose->Pos() - activeTarget;
    gz::math::Vector3d force = -this->stiffness * error - this->damping * (*velocity);
    bool saturated = false;
    if (force.Length() > this->maxForce && force.Length() > 0.0)
    {
      force *= this->maxForce / force.Length();
      saturated = true;
    }

    // Translational support only. Applying at the link origin introduces no
    // artificial orientation constraint or corrective torque.
    this->link.AddWorldForce(_ecm, force);

    gz::msgs::Vector3d stats;
    stats.set_x(error.Length());
    stats.set_y(force.Length());
    stats.set_z(saturated ? 1.0 : 0.0);
    this->statsPub.Publish(stats);
  }

  private: bool ResolveLink(gz::sim::EntityComponentManager &_ecm)
  {
    if (this->link.Entity() != gz::sim::kNullEntity)
      return true;

    gz::sim::Entity found = gz::sim::kNullEntity;
    _ecm.Each<gz::sim::components::Link, gz::sim::components::Name>(
        [&](const gz::sim::Entity &_entity,
            const gz::sim::components::Link *,
            const gz::sim::components::Name *_name)
        {
          const std::string scoped = gz::sim::scopedName(_entity, _ecm, "::", false);
          if (_name->Data() == this->linkName &&
              scoped.find("tether_test") != std::string::npos)
          {
            found = _entity;
            return false;
          }
          return true;
        });
    if (found == gz::sim::kNullEntity)
      return false;
    this->link = gz::sim::Link(found);
    this->link.EnableVelocityChecks(_ecm, true);
    return true;
  }

  private: template<typename T>
  T Read(
      const std::shared_ptr<const sdf::Element> &_sdf,
      const std::string &_name,
      const T &_default) const
  {
    return _sdf->HasElement(_name) ? _sdf->Get<T>(_name) : _default;
  }

  private: std::string linkName;
  private: gz::math::Vector3d target;
  private: gz::math::Vector3d initialTarget;
  private: double rampDuration{20.0};
  private: double stiffness{200.0};
  private: double damping{4.0};
  private: double maxForce{12.0};
  private: gz::sim::Link link{gz::sim::kNullEntity};
  private: gz::transport::Node node;
  private: gz::transport::Node::Publisher statsPub;
};
}

GZ_ADD_PLUGIN(
    static_catenary::StaticUpperConstraint,
    gz::sim::System,
    static_catenary::StaticUpperConstraint::ISystemConfigure,
    static_catenary::StaticUpperConstraint::ISystemPreUpdate)

GZ_ADD_PLUGIN_ALIAS(
    static_catenary::StaticUpperConstraint,
    "static_catenary::StaticUpperConstraint")


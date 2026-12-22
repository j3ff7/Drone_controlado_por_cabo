#include <algorithm>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <string>
#include <vector>

#include <gz/msgs/wrench.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/transport/Node.hh>
#include <sdf/Element.hh>

namespace catenary_benchmark
{
class Support : public gz::sim::System,
    public gz::sim::ISystemConfigure, public gz::sim::ISystemPreUpdate,
    public gz::sim::ISystemPostUpdate
{
 public:
  void Configure(const gz::sim::Entity &entity,
      const std::shared_ptr<const sdf::Element> &sdf,
      gz::sim::EntityComponentManager &, gz::sim::EventManager &) override
  {
    model = gz::sim::Model(entity);
    target = sdf->Get<gz::math::Vector3d>("target");
    count = sdf->Get<unsigned int>("segments");
    const auto output = sdf->Get<std::string>("output");
    log.open(output + "/samples.csv");
    log << std::setprecision(17)
        << "sim_s,wall_s,fx_n,fy_n,fz_n,saturated,vertex,x_m,y_m,z_m,qx,qy,qz,qw\n";
    lower.open(output + "/lower_wrench.csv");
    upper.open(output + "/upper_wrench.csv");
    for (auto *file : {&lower, &upper})
      *file << std::setprecision(17) << "sim_s,fx_n,fy_n,fz_n\n";
    node.Subscribe("/tether/root_wrench", &Support::Lower, this);
    node.Subscribe("/tether/tip_wrench", &Support::Upper, this);
    started = std::chrono::steady_clock::now();
  }

  void PreUpdate(const gz::sim::UpdateInfo &info,
      gz::sim::EntityComponentManager &ecm) override
  {
    if (info.paused)
      return;
    if (links.empty())
    {
      for (unsigned int i = 1; i <= count; ++i)
        links.emplace_back(model.LinkByName(ecm, "segment_" + std::to_string(i)));
      links.emplace_back(model.LinkByName(ecm, "tether_tip"));
      links.back().EnableVelocityChecks(ecm, true);
    }
    auto &tip = links.back();
    const auto pose = tip.WorldPose(ecm);
    const auto velocity = tip.WorldLinearVelocity(ecm);
    if (!pose || !velocity)
      return;
    force = 240.0 * (target - pose->Pos()) - 1.0 * (*velocity);
    saturated = force.Length() > 8.0;
    if (saturated)
      force *= 8.0 / force.Length();
    tip.AddWorldForce(ecm, force);
  }

  void PostUpdate(const gz::sim::UpdateInfo &info,
      const gz::sim::EntityComponentManager &ecm) override
  {
    if (info.paused || links.empty())
      return;
    const double t = std::chrono::duration<double>(info.simTime).count();
    if (t + 1e-9 < nextSample)
      return;
    nextSample = t + 0.10;
    const double wall = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - started).count();
    for (unsigned int i = 0; i < links.size(); ++i)
    {
      const auto pose = gz::sim::worldPose(links[i].Entity(), ecm);
      const auto p = pose.Pos();
      const auto q = pose.Rot();
      log << t << ',' << wall << ',' << force.X() << ',' << force.Y() << ','
          << force.Z() << ',' << saturated << ',' << i << ',' << p.X() << ','
          << p.Y() << ',' << p.Z() << ',' << q.X() << ',' << q.Y() << ',' << q.Z()
          << ',' << q.W() << '\n';
    }
    log.flush();
  }

 private:
  void Record(const gz::msgs::Wrench &wrench, std::ofstream &file)
  {
    std::lock_guard<std::mutex> guard(mutex);
    const auto &stamp = wrench.header().stamp();
    const auto &f = wrench.force();
    file << stamp.sec() + stamp.nsec() * 1e-9 << ','
         << f.x() << ',' << f.y() << ',' << f.z() << '\n';
  }

  void Lower(const gz::msgs::Wrench &wrench) { Record(wrench, lower); }
  void Upper(const gz::msgs::Wrench &wrench) { Record(wrench, upper); }

  gz::sim::Model model{gz::sim::kNullEntity};
  gz::math::Vector3d target, force;
  std::vector<gz::sim::Link> links;
  std::chrono::steady_clock::time_point started;
  std::ofstream log;
  std::ofstream lower, upper;
  std::mutex mutex;
  gz::transport::Node node;
  double nextSample{0.0};
  unsigned int count{0};
  bool saturated{false};
};
}

GZ_ADD_PLUGIN(catenary_benchmark::Support, gz::sim::System,
    gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate, gz::sim::ISystemPostUpdate)

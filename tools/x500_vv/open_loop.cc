// Gazebo Harmonic. The four stock MulticopterMotorModel systems own the
// filters, joint commands and applied wrenches. This system only supplies
// their setpoints and samples the ECM on both sides of Physics::Update.
#include <gz/msgs/convert/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Actuators.hh>
#include <gz/sim/components/ExternalWorldWrenchCmd.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/LinearVelocityCmd.hh>

#include <gz/sim/components/Atmosphere.hh>
#include <gz/sim/components/Wind.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <link.h>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace kestrel {
using namespace gz::sim;
using Vec = gz::math::Vector3d;
namespace comp = gz::sim::components;

class OpenLoop final : public System, public ISystemConfigure,
                       public ISystemConfigurePriority, public ISystemPreUpdate,
                       public ISystemUpdate, public ISystemPostUpdate {
 public:
  // PreUpdate before the motors, Update after *all* PreUpdates but before
  // Physics clears ExternalWorldWrenchCmd. This never writes a wrench.
  PriorityType ConfigurePriority() override { return -100; }

  void Configure(const Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                 EntityComponentManager &ecm, EventManager &) override {
    model = entity;
    Model x500(model);
    base = Link(x500.LinkByName(ecm, "base_link"));
    if (!base.Valid(ecm)) throw std::runtime_error("Missing base_link");
    base.EnableVelocityChecks(ecm);
    cg.X(sdf->Get<double>("cg_x"));
    cg.Y(sdf->Get<double>("cg_y"));
    cg.Z(sdf->Get<double>("cg_z"));
    initial.Set(sdf->Get<double>("vn"), -sdf->Get<double>("ve"), 0);
    slowdown = sdf->Get<double>("slowdown");
    for (int i = 0; i < 4; ++i) {
      auto name = "rotor_" + std::to_string(i);
      hubs[i] = Link(x500.LinkByName(ecm, name));
      joints[i] = x500.JointByName(ecm, name + "_joint");
      if (!hubs[i].Valid(ecm) || joints[i] == kNullEntity)
        throw std::runtime_error("Missing X500 rotor: " + name);
    }
    ecm.CreateComponent(model, comp::Actuators());
    std::string header;
    if (!std::getline(input, header) || !out) throw std::runtime_error("Cannot open CSV");
    out << std::setprecision(17)
        << "step,time_s,u0,u1,u2,u3,w0,w1,w2,w3,t0,t1,t2,t3,h,vn,ve,vd,"
           "roll,pitch,yaw,p,q,r,fx,fy,thrust,reaction,mx,my,mz\n";
  }

  void PreUpdate(const UpdateInfo &info, EntityComponentManager &ecm) override {
    if (info.paused) return;
    std::string line;
    if (!std::getline(input, line)) throw std::runtime_error("Missing command");
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream row(line);
    uint64_t step;
    if (!(row >> step) || step != info.iterations)
      throw std::runtime_error("Command / iteration mismatch");
    if (wind.is_open()) {
      double east;
      if (!(wind >> east)) throw std::runtime_error("Missing wind sample");
      auto entity = ecm.EntityByComponents(comp::Wind());
      auto velocity = ecm.Component<comp::WorldLinearVelocity>(entity);
      if (!velocity) throw std::runtime_error("Missing world wind");
      velocity->Data().Set(east, 0, 0);
    }
    auto &msg = ecm.Component<comp::Actuators>(model)->Data();
    msg.clear_velocity();
    for (int i = 0; i < 4; ++i) {
      double u;
      if (!(row >> u) || !(u >= 0 && u <= 1000))
        throw std::runtime_error("Invalid motor command");
      msg.add_velocity(u);
    }
    // One initial velocity in local FLU. A retained component would reset
    // velocity on every step, including when its value has been cleared to 0.
    if (initial.SquaredLength() > 0) {
      if (step == 1) ecm.CreateComponent(model, comp::LinearVelocityCmd(initial));
      if (step == 2) ecm.RemoveComponent<comp::LinearVelocityCmd>(model);
    }
  }

  void Update(const UpdateInfo &info, EntityComponentManager &ecm) override {
    if (info.paused) return;
    // The first unpowered step initializes the motor systems' components.
    if (info.iterations == 1) return;
    auto pose = base.WorldPose(ecm).value();
    auto body = [&](const Vec &v) { return pose.Rot().RotateVectorReverse(v); };
    auto wrench = [&](const Link &link) -> const gz::msgs::Wrench & {
      auto c = ecm.Component<comp::ExternalWorldWrenchCmd>(link.Entity());
      if (!c) throw std::runtime_error("Missing native motor wrench before physics");
      return c->Data();
    };
    moment = body(gz::msgs::Convert(wrench(base).torque()));
    reaction = -moment.Z();  // FRD about +down; rolling moment is in plane.
    force = Vec::Zero;
    for (int i = 0; i < 4; ++i) {
      auto f = body(gz::msgs::Convert(wrench(hubs[i]).force()));
      auto arm = body(hubs[i].WorldPose(ecm).value().Pos() - pose.Pos()) - cg;
      thrust[i] = f.Z();
      force += f;
      moment += arm.Cross(f);
    }
  }

  void PostUpdate(const UpdateInfo &info, const EntityComponentManager &ecm) override {
    if (info.paused) return;
    if (info.iterations == 1) {
      // Package-manager versions may differ from a locally loaded Harmonic.
      ecm.Each<comp::Atmosphere>([](const Entity &, const comp::Atmosphere *atm) {
        std::ofstream("atmosphere.txt") << std::setprecision(17)
            << atm->Data().Pressure() << " " << atm->Data().Temperature().Kelvin() << "\n";
        return false;
      });
      std::ofstream libs("libraries.txt");
      dl_iterate_phdr([](dl_phdr_info *lib, size_t, void *file) {
        const std::string path(lib->dlpi_name);
        if (path.find("/libgz-sim8") != std::string::npos ||
            path.find("/libgz-physics7") != std::string::npos ||
            path.find("/libgz-physics-dartsim") != std::string::npos ||
            path.find("/libgz-sim-") != std::string::npos ||
            path.find("/libdart.so") != std::string::npos)
          *static_cast<std::ofstream *>(file) << path << '\n';
        return 0;
      }, &libs);
    }
    const auto pose = base.WorldPose(ecm).value();
    const auto rot = pose.Rot();
    const auto w = base.WorldAngularVelocity(ecm).value();
    // Reference point is the composite mass centre, not the base_link origin.
    const auto offset = rot.RotateVector(cg);
    const auto v = base.WorldLinearVelocity(ecm).value() + w.Cross(offset);
    const auto rates = rot.RotateVectorReverse(w);
    out << info.iterations << ',' << std::chrono::duration<double>(info.simTime).count();
    for (auto u : ecm.Component<comp::Actuators>(model)->Data().velocity()) out << ',' << u;
    for (int i = 0; i < 4; ++i) {
      auto joint = ecm.Component<comp::JointVelocity>(joints[i]);
      if (!joint) throw std::runtime_error("Missing joint speed");
      out << ',' << joint->Data().at(0) * slowdown * (i < 2 ? 1 : -1);
    }
    for (auto t : thrust) out << ',' << t;
    // ENU -> NED and FLU -> FRD. World yaw starts at pi/2 (north).
    out << ',' << (pose.Pos() + offset).Z() << ',' << v.Y() << ',' << v.X() << ',' << -v.Z()
        << ',' << rot.Roll() << ',' << -rot.Pitch() << ',' << std::remainder(GZ_PI/2 - rot.Yaw(), 2*GZ_PI)
        << ',' << rates.X() << ',' << -rates.Y() << ',' << -rates.Z()
        << ',' << force.X() << ',' << -force.Y() << ',' << force.Z() << ',' << reaction
        << ',' << moment.X() << ',' << -moment.Y() << ',' << -moment.Z() << '\n';
  }

 private:
  std::ifstream input{"commands.csv"};
  std::ofstream out{"gazebo.csv"};
  Entity model;
  Link base;
  std::array<Link, 4> hubs;
  std::array<Entity, 4> joints;
  std::array<double, 4> thrust{};
  std::ifstream wind{"wind.txt"};
  Vec initial, cg, force, moment;
  double slowdown{}, reaction{};
};
}  // namespace kestrel

GZ_ADD_PLUGIN(kestrel::OpenLoop, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemConfigurePriority, gz::sim::ISystemPreUpdate,
              gz::sim::ISystemUpdate, gz::sim::ISystemPostUpdate)

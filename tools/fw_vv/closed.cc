// Gazebo Harmonic single rigid body. World NWU, link FLU, aero and logs FRD/NED.
#include <gz/plugin/Register.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/LinearVelocityCmd.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/ExternalWorldWrenchCmd.hh>
#include <algorithm>
#include <chrono>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <stdexcept>

namespace kestrel {
using namespace gz::sim;
using V = gz::math::Vector3d;
using Q = gz::math::Quaterniond;
V flip(const V &v) { return V(v.X(), -v.Y(), -v.Z()); }

class Wing final : public System, public ISystemConfigure,
                   public ISystemPreUpdate, public ISystemPostUpdate {
  using Clock = std::chrono::steady_clock;
  Clock::time_point start;
  unsigned steps = 1;
  std::array<double,4> target{};
  std::ofstream timing{"gazebo.ns"};
  Entity model;
  bool native = false;
  std::array<Entity,3> surfaces{};
  Link link;
  Q rotation;
  V speed, rates{0,0,0}, force, moment;
  std::array<double,4> act{};
  std::ifstream inputs;
  std::ofstream states;
  std::ofstream out{"gazebo.csv"};
  double dt, area, span, cl0, cla, limit, cd0, induced, cma, cme, claile, cnr;
  double maxThrust, watts, travel, motor, servo, rho0, rho, altitude=60;

 public:
  void Configure(const Entity &e, const std::shared_ptr<const sdf::Element> &s,
                 EntityComponentManager &ecm, EventManager &) override {
    if (s->HasElement("substeps")) steps=s->Get<unsigned>("substeps");
    if (!steps || steps>8) throw std::runtime_error("bad substep count");
    model=e;
    link=Link(Model(e).LinkByName(ecm,"base_link"));
    inputs.open("commands.fifo");
    states.open("states.fifo");
    if (!link.Valid(ecm) || !inputs || !out || !states) throw std::runtime_error("missing model or IO");
    link.EnableVelocityChecks(ecm);
    native = s->HasElement("native_ald");
    if (native) {
      for (int i=0; i<3; ++i) {
        surfaces[i]=Model(e).JointByName(ecm,"surface"+std::to_string(i));
        if (surfaces[i]==kNullEntity) throw std::runtime_error("missing surface");
        ecm.SetComponentData<components::JointPosition>(surfaces[i],std::vector<double>{0.0});
      }
    }
    const auto inertial = ecm.Component<components::Inertial>(link.Entity())->Data();
    auto matrix = inertial.MassMatrix();
    std::ofstream audit("gazebo.inertia");
    audit << std::setprecision(17) << matrix.Mass();
    for (auto v : {matrix.DiagonalMoments(), matrix.OffDiagonalMoments(), inertial.Pose().Pos()})
      for (int i=0; i<3; ++i) audit << " " << v[i];
    audit << "\n";
    auto get=[&](const char *key){return s->Get<double>(key);};
    area=get("area_m2"); span=get("span_m"); cl0=get("cl0"); cla=get("cla");
    limit=get("cl_max"); cd0=get("cd0"); induced=get("induced");
    cma=get("cm_alpha"); cme=get("cm_e"); claile=get("cl_a"); cnr=get("cn_r");
    maxThrust=get("max_thrust_n"); watts=get("power_w")*get("efficiency");
    travel=get("throw_deg")*M_PI/180; motor=get("motor_tau_s"); servo=get("servo_tau_s");
    rho0=get("rho0"); dt=get("dt"); altitude=get("altitude_m");
    rotation=Q(0,-get("alpha"),-M_PI/2);
    speed=V(get("release_mps"),0,0);
    altitude=get("release_agl");
    act={get("power"),0,get("elevator"),0};
    out<<std::setprecision(16)<<"t,v,roll,pitch,yaw,p,q,r,h,n,e,fx,fy,fz,mx,my,mz,throttle,ail,ele,rud,rho,u_body,v_body,w_body\n";
  }

  void PreUpdate(const UpdateInfo &info, EntityComponentManager &ecm) override {
    if (info.paused) return;
    if (std::abs(std::chrono::duration<double>(info.dt).count()-dt)>1e-9)
      throw std::runtime_error("wrong physics step");
    if(info.iterations==1) ecm.CreateComponent(model,components::LinearVelocityCmd(flip(speed)));
    if(info.iterations==2) ecm.RemoveComponent<components::LinearVelocityCmd>(model);
    if ((info.iterations-1)%steps==0) {
      unsigned long k;
      if (!(inputs>>k) || k!=(info.iterations-1)/steps+1)
        throw std::runtime_error("tick mismatch");
      for (auto &u : target) {
        if (!(inputs>>u) || !std::isfinite(u) || std::abs(u)>1)
          throw std::runtime_error("invalid command");
      }
      start=Clock::now();
    }
    for(int i=0;i<4;++i)
      act[i]+=(target[i]-act[i])*(1-std::exp(-dt/(i?servo:motor)));
    const double v=std::max(0.01,speed.Length()), a=atan2(speed.Z(),speed.X());
    const double beta=asin(std::clamp(speed.Y()/v,-1.,1.)), chord=area/span;
    const double da=act[1]*travel, de=act[2]*travel, dr=act[3]*travel;
    rho=rho0*pow(1-0.0065*(altitude-60)/(288.15-0.0065*79.11),4.25588);
    const double qs=0.5*rho*v*v*area;
    const double thrust=act[0]*std::min(maxThrust*rho/1.225,watts/v);
    if (native) {
      // Prescribed joint readings for AdvancedLiftDrag. No custom aero here.
      for (int i=0; i<3; ++i)
        ecm.SetComponentData<components::JointPosition>(
            surfaces[i],std::vector<double>{act[i+1]*travel});
      if (info.iterations==1)
        ecm.SetComponentData<components::WorldLinearVelocity>(
            link.Entity(),rotation.RotateVector(flip(speed)));
      force=V(thrust,0,0);
      moment=V::Zero;
      link.AddWorldWrench(ecm,rotation.RotateVector(force),moment);
      return;
    }
    const double cl=std::clamp(cl0+cla*a-0.22*de,-limit,limit);
    const double cd=cd0+induced*cl*cl+0.12*beta*beta+0.035*(da*da+de*de+dr*dr);
    const double cy=-0.65*beta-0.17*dr;
    const double cx=-cd*cos(beta)-cy*sin(beta);
    force=V(thrust+qs*(cx*cos(a)+cl*sin(a)),qs*(cy*cos(beta)-cd*sin(beta)),
            qs*(cx*sin(a)-cl*cos(a)));
    V reduced=rates*(0.5/v);
    moment=V(qs*span*(claile*da-0.065*beta-0.5*span*reduced.X()),
             qs*chord*(cma*a+cme*de-10*chord*reduced.Y()),
             qs*span*(cnr*dr+0.1*beta-0.22*span*reduced.Z()));
    link.AddWorldWrench(ecm,rotation.RotateVector(flip(force)),rotation.RotateVector(flip(moment)));
  }

  void PostUpdate(const UpdateInfo &info,const EntityComponentManager &ecm) override {
    if(info.paused) return;
    const auto pose=link.WorldPose(ecm).value();
    rotation=pose.Rot();
    altitude=pose.Pos().Z();
    speed=flip(rotation.RotateVectorReverse(link.WorldLinearVelocity(ecm).value()));
    rates=flip(rotation.RotateVectorReverse(link.WorldAngularVelocity(ecm).value()));
    if (info.iterations%steps) return;
    timing << std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-start).count() << '\n';
    auto angles=flip(rotation.Euler());
    // World NWU/FLU to the FRD/NED HIL sensor convention. One reply per command.
    auto vel=flip(link.WorldLinearVelocity(ecm).value());
    states<<std::setprecision(16)<<info.iterations;
    for(auto vec:{flip(pose.Pos()),vel,angles,rates,speed})
      for(int i=0;i<3;++i)states<<' '<<vec[i];
    states<<std::endl;
    out<<info.iterations*dt<<','<<speed.Length();
    for(auto vec:{angles,rates}) for(int i=0;i<3;++i) out<<','<<vec[i]*180/M_PI;
    out<<','<<altitude<<','<<pose.Pos().X()<<','<<-pose.Pos().Y();
    for(auto vec:{force,moment}) for(int i=0;i<3;++i) out<<','<<vec[i];
    for(double u:act) out<<','<<u;
    out<<','<<rho<<','<<speed.X()<<','<<speed.Y()<<','<<speed.Z()<<'\n';
    if(info.iterations%250==0) out.flush();
  }
};

// Loaded after the stock plugin. Record combined loads before physics consumes them.
class ReadLoads final : public System, public ISystemConfigure, public ISystemPreUpdate {
  Link link;
  std::ofstream out{"wrench.csv"};
 public:
  void Configure(const Entity &e,const std::shared_ptr<const sdf::Element> &,
                 EntityComponentManager &ecm,EventManager &) override {
    link=Link(Model(e).LinkByName(ecm,"base_link"));
    out<<std::setprecision(16);
  }
  void PreUpdate(const UpdateInfo &info,EntityComponentManager &ecm) override {
    if (info.paused) return;
    const auto rot=link.WorldPose(ecm).value().Rot();
    const auto &w=ecm.Component<components::ExternalWorldWrenchCmd>(link.Entity())->Data();
    out<<info.iterations;
    for (const auto &v : {w.force(),w.torque()}) {
      const auto b=flip(rot.RotateVectorReverse(V(v.x(),v.y(),v.z())));
      out<<','<<b.X()<<','<<b.Y()<<','<<b.Z();
    }
    out<<'\n';
  }
};
}
GZ_ADD_PLUGIN(kestrel::ReadLoads,gz::sim::System,gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate)
GZ_ADD_PLUGIN(kestrel::Wing,gz::sim::System,gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate,gz::sim::ISystemPostUpdate)

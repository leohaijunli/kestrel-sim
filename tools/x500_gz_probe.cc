// Gazebo Sim 8: load these two systems immediately before and after Physics.
// Same-priority Update systems execute serially, in load order. This measures
// the Physics::Update window including dispatch, not only DART integration.
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <chrono>
#include <fstream>

namespace kestrel {
using Clock = std::chrono::steady_clock;
using namespace std::chrono;
static Clock::time_point begin;
static uint64_t iteration;
class Before final : public gz::sim::System, public gz::sim::ISystemUpdate {
 public:
  void Update(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &) override {
    iteration = info.iterations;
    begin = Clock::now();
  }
};

class After final : public gz::sim::System, public gz::sim::ISystemUpdate {
  std::ofstream out{"physics.csv"};
 public:
  void Update(const gz::sim::UpdateInfo &info, gz::sim::EntityComponentManager &) override {
    const auto end = Clock::now();
    if (info.paused) return;
    out << info.iterations << ',' << duration_cast<nanoseconds>(info.simTime).count()
        << ',' << duration_cast<nanoseconds>(begin.time_since_epoch()).count()
        << ',' << (iteration == info.iterations ? duration_cast<nanoseconds>(end - begin).count() : -1)
        << '\n';
    if (info.iterations % 128 == 0) out.flush();
  }
};
}
GZ_ADD_PLUGIN(kestrel::Before, gz::sim::System, gz::sim::ISystemUpdate)
GZ_ADD_PLUGIN(kestrel::After, gz::sim::System, gz::sim::ISystemUpdate)

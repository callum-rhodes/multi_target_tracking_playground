#include "sim/Scenario.hpp"
#include <numbers>
#include <stdexcept>
#include "tracking/CentralisedTracker.hpp"
#include "tracking/Decentralised.hpp"

namespace sfsim {

namespace {
std::unique_ptr<TrajectoryModel> makeTrajectory(const TargetSpec& t) {
  switch (t.trajectory) {
    case TrajectoryType::ConstantVelocity: return std::make_unique<ConstantVelocity>();
    case TrajectoryType::CoordinatedTurn:  return std::make_unique<CoordinatedTurn>(t.turn_rate);
  }
  throw std::invalid_argument("makeTrajectory: unregistered TrajectoryType");
}
}  // namespace

Simulation buildSimulation(const ScenarioConfig& sc) {
  Simulation sim(sc.sim);
  sim.trackerParams() = sc.tracker;     // assign into the sim-owned params: the tracker holds a reference to them
  sim.comms().config() = sc.comms;

  std::vector<std::pair<TrackerId, Vec3>> comms_nodes;
  for (std::size_t i = 0; i < sc.sensors.size(); ++i) {
    SensorConfig c = sc.sensors[i];
    // The tracker code indexes `sensors` by id (sensors.at(m.sensor)) and uses ids as bit
    // positions, so id must equal index. Assigning it here makes a mismatch impossible.
    c.id = static_cast<SensorId>(i);
    sim.addSensor(c);
    comms_nodes.emplace_back(c.id, c.pose.position);
  }

  sim.comms().updateTopology(comms_nodes);

  for (const auto& ts : sc.targets) {
    Target t;
    t.id = ts.id; t.state.pos = ts.pos; t.state.vel = ts.vel;
    t.birth_time = ts.birth_time; t.death_time = ts.death_time;
    t.model = makeTrajectory(ts);
    sim.addTarget(std::move(t));
  }

  // Fusion is created last: it needs the final sensor count and references the sim's params/comms.
  if (sc.decentralised)
    sim.setFusion(std::make_unique<DecentralisedFusion>(sim.trackerParams(), sim.sensors().size(), sim.comms()));
  else
    sim.setFusion(std::make_unique<CentralisedTracker>(sim.trackerParams()));
  return sim;
}

}  // namespace sfsim
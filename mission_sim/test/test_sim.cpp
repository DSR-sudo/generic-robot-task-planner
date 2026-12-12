#include <cassert>
#include <filesystem>
#include <fstream>
#include <iostream>

#include "mission_core/mission_tree.hpp"
#include "mission_core/safety.hpp"
#include "mission_sim/sim_executor.hpp"

namespace
{

mission_core::WorldState world_at(double now)
{
  mission_core::WorldState world;
  world.now_s = now;
  world.dt_s = 0.1;
  world.observed_at_s = now;
  world.connected = true;
  world.valid = true;
  world.position.valid = true;
  world.landed = true;
  return world;
}

void test_action_is_idempotent()
{
  const auto path = std::filesystem::temp_directory_path() / "mission_sim_idempotent.xml";
  {
    std::ofstream output(path);
    output << R"xml(<root><BehaviorTree ID="MainTree"><ExecuteAction id="a" capability="wait"/></BehaviorTree></root>)xml";
  }
  mission_sim::SimExecutor executor;
  executor.set_duration("wait", 0.2);
  mission_core::MissionTree tree(path.string());
  mission_core::SafetySupervisor safety;
  auto world = world_at(0.0);
  auto result = tree.tick(world, executor.capabilities(world), {}, executor, safety);
  assert(result.runtime.status == mission_core::MissionStatus::running);
  const auto first_id = executor.active_intent().action_id;
  world = world_at(0.1);
  result = tree.tick(world, executor.capabilities(world), {}, executor, safety);
  assert(first_id == executor.active_intent().action_id || result.runtime.status == mission_core::MissionStatus::succeeded);
  world = world_at(0.3);
  result = tree.tick(world, executor.capabilities(world), {}, executor, safety);
  assert(result.runtime.status == mission_core::MissionStatus::succeeded);
  std::error_code error;
  std::filesystem::remove(path, error);
}

void test_action_ids()
{
  const auto path = std::filesystem::temp_directory_path() / "mission_sim_action_ids.xml";
  {
    std::ofstream output(path);
    output << R"xml(<root><BehaviorTree ID="MainTree"><Sequence>
      <ExecuteAction capability="navigate"/>
      <ExecuteAction capability="hold"/>
      <ExecuteAction id="ExecuteAction" capability="land"/>
    </Sequence></BehaviorTree></root>)xml";
  }
  mission_sim::SimExecutor executor;
  mission_core::MissionTree tree(path.string());
  mission_core::SafetySupervisor safety;
  auto tick = [&](double at) {
    auto world = world_at(at);
    return tree.tick(world, executor.capabilities(world), {}, executor, safety);
  };
  const auto first = tick(0).runtime;
  const auto second = tick(1).runtime;
  const auto third = tick(2).runtime;
  assert(first.active_capability == "navigate" && second.active_capability == "hold");
  assert(first.active_action_id != second.active_action_id);
  assert(third.active_action_id == "ExecuteAction" && third.active_capability == "land");
  const auto last = executor.active_intent();
  const auto result = tick(3);
  assert(result.runtime.status == mission_core::MissionStatus::succeeded);
  std::string reason;
  assert(executor.submit(last, 4, reason) && executor.active_intent().action_id.empty());
  auto conflicting = last;
  conflicting.capability = "hold";
  assert(!executor.submit(conflicting, 4, reason));
  conflicting.mission_id = "another_mission";
  assert(executor.submit(conflicting, 4, reason));
  assert(executor.feedback(last.action_id).status == mission_core::ActionStatus::accepted);
  for (const auto *id : {"a", ""}) {
    std::ofstream output(path);
    output << R"xml(<root><BehaviorTree ID="MainTree"><Sequence>
      <ExecuteAction id="a" capability="wait"/>
      <ExecuteAction id=")xml" << id << R"xml(" capability="hold"/>
    </Sequence></BehaviorTree></root>)xml";
    output.close();
    bool rejected = false;
    try {mission_core::MissionTree invalid(path.string());}
    catch (const std::runtime_error &) {rejected = true;}
    assert(rejected);
  }
  std::filesystem::remove(path);
}

void test_event_wait_and_capability_failure()
{
  const auto path = std::filesystem::temp_directory_path() / "mission_sim_event.xml";
  {
    std::ofstream output(path);
    output << R"xml(<root><BehaviorTree ID="MainTree"><Sequence><WaitEvent event="go"/><ExecuteAction id="move" capability="navigate"/></Sequence></BehaviorTree></root>)xml";
  }
  mission_sim::SimExecutor executor;
  mission_core::MissionTree tree(path.string());
  mission_core::SafetySupervisor safety;
  auto world = world_at(0.0);
  auto result = tree.tick(world, executor.capabilities(world), {}, executor, safety);
  assert(result.runtime.status == mission_core::MissionStatus::running);
  world = world_at(0.1);
  executor.set_capability("navigate", mission_core::CapabilityAvailability::unavailable, "simulated unavailable");
  result = tree.tick(world, executor.capabilities(world), {{"go", {}, 0.1}}, executor, safety);
  result = tree.tick(world, executor.capabilities(world), {}, executor, safety);
  assert(result.runtime.status == mission_core::MissionStatus::failed);
  assert(!result.error.empty());
  std::error_code error;
  std::filesystem::remove(path, error);
}

void test_safety_pauses_and_resumes()
{
  const auto path = std::filesystem::temp_directory_path() / "mission_sim_safety.xml";
  {
    std::ofstream output(path);
    output << R"xml(<root><BehaviorTree ID="MainTree"><ExecuteAction id="wait" capability="wait"/></BehaviorTree></root>)xml";
  }
  mission_sim::SimExecutor executor;
  executor.set_duration("wait", 0.4);
  mission_core::MissionTree tree(path.string());
  mission_core::SafetySupervisor safety;
  auto world = world_at(0.0);
  auto result = tree.tick(world, executor.capabilities(world), {}, executor, safety);
  assert(result.runtime.status == mission_core::MissionStatus::running);
  world = world_at(0.1);
  world.connected = false;
  result = tree.tick(world, executor.capabilities(world), {}, executor, safety);
  assert(result.runtime.status == mission_core::MissionStatus::paused);
  world = world_at(0.2);
  world.connected = true;
  result = tree.tick(world, executor.capabilities(world), {}, executor, safety);
  assert(result.runtime.status == mission_core::MissionStatus::running);
  world = world_at(0.6);
  result = tree.tick(world, executor.capabilities(world), {}, executor, safety);
  assert(result.runtime.status == mission_core::MissionStatus::succeeded);
  std::error_code error;
  std::filesystem::remove(path, error);
}

}  // namespace

int main()
{
  test_action_is_idempotent();
  test_action_ids();
  test_event_wait_and_capability_failure();
  test_safety_pauses_and_resumes();
  std::cout << "mission_sim tests passed" << std::endl;
  return 0;
}

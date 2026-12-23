#include <chrono>
#include <filesystem>
#include <thread>
#include <unistd.h>

#include "gtest/gtest.h"
#include "sura_safety/diagnostics_monitor.hpp"
#include "sura_safety/safety_blackboard.hpp"
#include "sura_safety/safety_ask_state.hpp"
#include "sura_safety/critical_safety_state.hpp"

using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using namespace std::chrono_literals;

class DiagnosticsTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("diagnostics_contract_test",
      rclcpp::NodeOptions().use_intra_process_comms(true));
    monitor = std::make_shared<sura_safety::DiagnosticsMonitor>(node, "/test_diagnostics", "/robot_a/", 0.15);
    pub = node->create_publisher<DiagnosticArray>("/test_diagnostics", 10);
    executor.add_node(node);
    blackboard = BT::Blackboard::create();
    blackboard->set("ros_node", node);
    blackboard->set("diagnostics_monitor", monitor);
    blackboard->set("safety_ask_state", std::make_shared<sura_safety::SafetyAskState>());
    critical_state = std::make_shared<sura_safety::CriticalSafetyState>();
    blackboard->set("critical_safety_state", critical_state);
    sura_safety::registerSafetyNodes(factory);
  }

  DiagnosticStatus leaf(const std::string & source, unsigned char level = DiagnosticStatus::OK,
    const std::string & display = "/ROBOTS/ROBOT_A/Sensors/GPS")
  {
    DiagnosticStatus status;
    status.name = display;
    status.level = level;
    diagnostic_msgs::msg::KeyValue identity;
    identity.key = "source_name";
    identity.value = source;
    status.values.push_back(identity);
    return status;
  }

  void publish(std::vector<DiagnosticStatus> statuses)
  {
    auto msg = std::make_unique<DiagnosticArray>();
    msg->status = std::move(statuses);
    pub->publish(std::move(msg));
    executor.spin_some();
  }

  BT::Tree tree(const std::string & nodes)
  {
    return factory.createTreeFromText(
      "<root main_tree_to_execute=\"Test\"><BehaviorTree ID=\"Test\">" + nodes +
      "</BehaviorTree></root>", blackboard);
  }

  rclcpp::Node::SharedPtr node;
  std::shared_ptr<sura_safety::DiagnosticsMonitor> monitor;
  std::shared_ptr<sura_safety::CriticalSafetyState> critical_state;
  rclcpp::Publisher<DiagnosticArray>::SharedPtr pub;
  rclcpp::executors::SingleThreadedExecutor executor;
  BT::Blackboard::Ptr blackboard;
  BT::BehaviorTreeFactory factory;
};

TEST_F(DiagnosticsTest, IdentitySurvivesDisplayRenameAndSeparatesRobots)
{
  publish({leaf("/robot_a/Sensors/GPS", DiagnosticStatus::WARN),
    leaf("/robot_b/Sensors/GPS", DiagnosticStatus::ERROR, "/ROBOTS/ROBOT_B/Sensors/GPS")});
  ASSERT_TRUE(monitor->isWarn("Sensors/GPS"));
  EXPECT_TRUE(monitor->isErrorOrStale("/robot_b/Sensors/GPS"));
  publish({leaf("/robot_a/Sensors/GPS", DiagnosticStatus::WARN, "/fleet/vehicles/arbitrary/gps")});
  EXPECT_TRUE(monitor->isWarn("Sensors/GPS"));
  EXPECT_TRUE(monitor->hasStatus("/fleet/vehicles/arbitrary/gps"));
  EXPECT_FALSE(monitor->hasStatus("/ROBOTS/ROBOT_A/Sensors/GPS"));
  EXPECT_FALSE(monitor->hasStatus("/robot_b/Sensors/GPS"));
}

TEST_F(DiagnosticsTest, RejectsAmbiguousSourceIdentity)
{
  publish({leaf("/robot_a/Sensors/GPS"),
    leaf("/robot_a/Sensors/GPS", DiagnosticStatus::ERROR, "/other/gps")});
  EXPECT_FALSE(monitor->hasStatus("Sensors/GPS"));
}

TEST_F(DiagnosticsTest, ReceptionExpiresAndRecovers)
{
  publish({leaf("/robot_a/Sensors/GPS")});
  ASSERT_TRUE(monitor->hasStatus("Sensors/GPS"));
  std::this_thread::sleep_for(180ms);
  EXPECT_TRUE(monitor->isErrorOrStale("Sensors/GPS"));
  publish({leaf("/robot_a/Sensors/GPS")});
  EXPECT_FALSE(monitor->isErrorOrStale("Sensors/GPS"));
  publish({});
  EXPECT_FALSE(monitor->hasStatus("Sensors/GPS"));
}

TEST_F(DiagnosticsTest, OkCountRearmsAfterTimeoutAndOnlyAfterOk)
{
  const auto source = "/robot_a/Sensors/GPS";
  publish({leaf(source, DiagnosticStatus::OK)});
  const auto initial = monitor->okCount("Sensors/GPS");
  EXPECT_EQ(initial, 1u);
  publish({leaf(source, DiagnosticStatus::OK)});
  EXPECT_EQ(monitor->okCount("Sensors/GPS"), initial);

  std::this_thread::sleep_for(180ms);
  ASSERT_TRUE(monitor->isErrorOrStale("Sensors/GPS"));
  publish({leaf(source, DiagnosticStatus::OK)});
  EXPECT_EQ(monitor->okCount("Sensors/GPS"), initial + 1);

  publish({leaf(source, DiagnosticStatus::WARN)});
  publish({leaf(source, DiagnosticStatus::ERROR)});
  publish({leaf(source, DiagnosticStatus::WARN)});
  EXPECT_EQ(monitor->okCount("Sensors/GPS"), initial + 1);
  publish({leaf(source, DiagnosticStatus::OK)});
  EXPECT_EQ(monitor->okCount("Sensors/GPS"), initial + 2);
}

TEST_F(DiagnosticsTest, ConditionsUseExplicitIdentityAndStalePolicy)
{
  auto check = tree("<SafetyError name=\"arbitrary_label\" diagnostic=\"Navigation/DepthLimit\"/>");
  publish({leaf("/robot_a/Navigation/DepthLimit", DiagnosticStatus::ERROR)});
  EXPECT_EQ(check.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard->get<std::string>("mission_control"), "pause");
  publish({leaf("/robot_a/Navigation/DepthLimit", DiagnosticStatus::STALE)});
  EXPECT_EQ(check.tickRoot(), BT::NodeStatus::FAILURE);
  auto critical = tree("<SafetyCriticalError diagnostic=\"Sensors/IMU\" expected_state=\"ERROR_OR_STALE\"/>");
  publish({leaf("/robot_a/Sensors/IMU", DiagnosticStatus::STALE)});
  EXPECT_EQ(critical.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard->get<std::string>("mission_control"), "failed");
}

TEST_F(DiagnosticsTest, SafetyWarningMatchesOnlyWarn)
{
  auto warning = tree("<SafetyWarning diagnostic=\"Navigation/FastLIO/EffectivePoints\"/>");
  const auto source = "/robot_a/Navigation/FastLIO/EffectivePoints";
  publish({leaf(source, DiagnosticStatus::WARN)});
  EXPECT_EQ(warning.tickRoot(), BT::NodeStatus::SUCCESS);
  for (const auto level : {DiagnosticStatus::OK, DiagnosticStatus::ERROR,
      DiagnosticStatus::STALE})
  {
    publish({leaf(source, level)});
    EXPECT_EQ(warning.tickRoot(), BT::NodeStatus::FAILURE);
  }
  publish({});
  EXPECT_EQ(warning.tickRoot(), BT::NodeStatus::FAILURE);
}

TEST_F(DiagnosticsTest, CriticalNavigationFailureHasAnExplanation)
{
  auto critical = tree(
    "<SafetyCriticalError diagnostic=\"Navigation/Frequency\" expected_state=\"ERROR_OR_STALE\"/>");
  publish({leaf("/robot_a/Navigation/Frequency", DiagnosticStatus::STALE)});
  EXPECT_EQ(critical.tickRoot(), BT::NodeStatus::SUCCESS);
  const auto incident = critical_state->first();
  ASSERT_TRUE(incident.has_value());
  EXPECT_EQ(incident->first, "Navigation/Frequency");
  EXPECT_NE(incident->second.find("Navigation/Frequency has stopped updating"),
    std::string::npos);

  publish({leaf("/robot_a/Navigation/Frequency", DiagnosticStatus::OK)});
  EXPECT_EQ(critical.tickRoot(), BT::NodeStatus::FAILURE);
  EXPECT_FALSE(critical_state->first().has_value());

  auto imu = tree("<SafetyCriticalError diagnostic=\"Sensors/IMU\"/>");
  publish({leaf("/robot_a/Sensors/IMU", DiagnosticStatus::ERROR)});
  EXPECT_EQ(imu.tickRoot(), BT::NodeStatus::SUCCESS);
  const auto second_incident = critical_state->first();
  ASSERT_TRUE(second_incident.has_value());
  EXPECT_NE(second_incident->second.find("Sensors/IMU reports an error"), std::string::npos);
}

TEST_F(DiagnosticsTest, BatteryFaultStaysLatchedUntilManualReset)
{
  auto critical = tree(
    "<SafetyCriticalError diagnostic=\"Sensors/Battery\" expected_state=\"ERROR_OR_STALE\" "
    "track_incident=\"true\" latch_until_reset=\"true\"/>");
  const std::string key = "safety_incident_generation:/robot_a/Sensors/Battery";
  const std::string source = "/robot_a/Sensors/Battery";

  publish({leaf("/robot_a/Sensors/Battery", DiagnosticStatus::ERROR)});
  EXPECT_EQ(critical.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard->get<uint64_t>(key), 1u);
  EXPECT_EQ(critical.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard->get<uint64_t>(key), 1u);
  EXPECT_TRUE(critical_state->isLatched(source));

  publish({});
  EXPECT_EQ(critical.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_TRUE(critical_state->isLatched(source));
  publish({leaf("/robot_a/Sensors/Battery", DiagnosticStatus::ERROR)});
  EXPECT_EQ(critical.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard->get<uint64_t>(key), 1u);

  publish({leaf("/robot_a/Sensors/Battery", DiagnosticStatus::OK)});
  EXPECT_EQ(critical.tickRoot(), BT::NodeStatus::SUCCESS);
  auto policy = tree(
    "<UpdateMissionControlFromSafety critical_diagnostics=\"Sensors/Battery\" "
    "recoverable_diagnostics=\"Navigation/AreaLimit\" "
    "stale_error_diagnostics=\"Sensors/Battery\"/>");
  EXPECT_EQ(policy.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard->get<std::string>("mission_control"), "failed");
  EXPECT_TRUE(critical_state->reset(source));
  EXPECT_EQ(critical.tickRoot(), BT::NodeStatus::FAILURE);
  publish({leaf("/robot_a/Sensors/Battery", DiagnosticStatus::STALE)});
  EXPECT_EQ(critical.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard->get<uint64_t>(key), 2u);
}

TEST_F(DiagnosticsTest, CriticalIncidentStartsAgainAfterRecovery)
{
  auto critical = tree(
    "<SafetyCriticalError diagnostic=\"Sensors/IMU\" track_incident=\"true\"/>");
  const std::string key = "safety_incident_generation:/robot_a/Sensors/IMU";
  publish({leaf("/robot_a/Sensors/IMU", DiagnosticStatus::ERROR)});
  EXPECT_EQ(critical.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(critical.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard->get<uint64_t>(key), 1u);
  publish({leaf("/robot_a/Sensors/IMU", DiagnosticStatus::OK)});
  EXPECT_EQ(critical.tickRoot(), BT::NodeStatus::FAILURE);
  publish({leaf("/robot_a/Sensors/IMU", DiagnosticStatus::ERROR)});
  EXPECT_EQ(critical.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard->get<uint64_t>(key), 2u);
}

TEST_F(DiagnosticsTest, BatteryFaultSurvivesRunnerRestart)
{
  const std::string source = "/robot_a/Sensors/Battery";
  const auto directory = std::filesystem::temp_directory_path() /
    ("sura_safety_test_" + std::to_string(getpid()) + "_" +
    std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  critical_state->configurePersistence(directory, {source});
  EXPECT_TRUE(critical_state->latch(source, "Battery low"));

  auto recovered = std::make_shared<sura_safety::CriticalSafetyState>();
  recovered->configurePersistence(directory, {source});
  ASSERT_TRUE(recovered->isLatched(source));
  blackboard->set("critical_safety_state", recovered);
  auto critical = tree(
    "<SafetyCriticalError diagnostic=\"Sensors/Battery\" track_incident=\"true\" "
    "latch_until_reset=\"true\"/>");
  publish({leaf(source, DiagnosticStatus::OK)});
  EXPECT_EQ(critical.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard->get<uint64_t>("safety_incident_generation:" + source), 1u);

  EXPECT_TRUE(recovered->reset(source));
  auto after_reset = std::make_shared<sura_safety::CriticalSafetyState>();
  after_reset->configurePersistence(directory, {source});
  EXPECT_FALSE(after_reset->isLatched(source));
  std::filesystem::remove_all(directory);
}

TEST_F(DiagnosticsTest, SafetyErrorAskWaitsAndRearmsAfterClear)
{
  auto ask = tree("<SafetyErrorAsk diagnostic=\"Navigation/FrontObstacle\"/>");
  auto state = blackboard->get<std::shared_ptr<sura_safety::SafetyAskState>>("safety_ask_state");
  publish({leaf("/robot_a/Navigation/FrontObstacle", DiagnosticStatus::ERROR)});
  EXPECT_EQ(ask.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard->get<std::string>("mission_control"), "ask");
  EXPECT_FALSE(blackboard->getEntry("mission_state"));
  ASSERT_TRUE(state->pending());

  state->resolve();
  EXPECT_EQ(ask.tickRoot(), BT::NodeStatus::FAILURE);
  publish({leaf("/robot_a/Navigation/FrontObstacle", DiagnosticStatus::OK)});
  EXPECT_EQ(ask.tickRoot(), BT::NodeStatus::FAILURE);
  publish({leaf("/robot_a/Navigation/FrontObstacle", DiagnosticStatus::ERROR)});
  EXPECT_EQ(ask.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_TRUE(state->pending());
}

TEST_F(DiagnosticsTest, SafetyErrorAskAbortStaysLatchedUntilDiagnosticClears)
{
  auto ask = tree("<SafetyErrorAsk diagnostic=\"Navigation/FrontObstacle\"/>");
  auto state = blackboard->get<std::shared_ptr<sura_safety::SafetyAskState>>("safety_ask_state");
  publish({leaf("/robot_a/Navigation/FrontObstacle", DiagnosticStatus::ERROR)});
  EXPECT_EQ(ask.tickRoot(), BT::NodeStatus::SUCCESS);
  state->abort();
  EXPECT_EQ(ask.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard->get<std::string>("mission_control"), "failed");
  EXPECT_FALSE(blackboard->getEntry("mission_state"));
  publish({leaf("/robot_a/Navigation/FrontObstacle", DiagnosticStatus::OK)});
  EXPECT_EQ(ask.tickRoot(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(state->blocked_sources.empty());
}

TEST_F(DiagnosticsTest, HealthyGpsPreventsFalseUnavailableCondition)
{
  auto check = tree("<DiagnosticsUnavailableFor diagnostics=\"Sensors/GPS,Sensors/ArucoPose\" seconds=\"0.01\"/>");
  publish({leaf("/robot_a/Sensors/GPS")});
  EXPECT_EQ(check.tickRoot(), BT::NodeStatus::FAILURE);
  std::this_thread::sleep_for(20ms);
  EXPECT_EQ(check.tickRoot(), BT::NodeStatus::FAILURE);
  publish({});
  EXPECT_EQ(check.tickRoot(), BT::NodeStatus::FAILURE);
  std::this_thread::sleep_for(20ms);
  EXPECT_EQ(check.tickRoot(), BT::NodeStatus::SUCCESS);
  publish({leaf("/robot_a/Sensors/GPS")});
  EXPECT_EQ(check.tickRoot(), BT::NodeStatus::FAILURE);
}

TEST_F(DiagnosticsTest, UnavailableConditionAdvancesIncidentOnlyAfterRecovery)
{
  auto check = tree(
    "<DiagnosticsUnavailableFor diagnostics=\"Sensors/GPS,Sensors/ArucoPose\" "
    "seconds=\"0.01\" track_incident=\"true\"/>");
  const std::string key =
    "safety_incident_generation:/robot_a/Sensors/GPS,Sensors/ArucoPose";

  publish({});
  EXPECT_EQ(check.tickRoot(), BT::NodeStatus::FAILURE);
  std::this_thread::sleep_for(20ms);
  EXPECT_EQ(check.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard->get<uint64_t>(key), 1u);
  EXPECT_EQ(check.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard->get<uint64_t>(key), 1u);

  publish({leaf("/robot_a/Sensors/GPS")});
  EXPECT_EQ(check.tickRoot(), BT::NodeStatus::FAILURE);
  publish({});
  EXPECT_EQ(check.tickRoot(), BT::NodeStatus::FAILURE);
  std::this_thread::sleep_for(20ms);
  EXPECT_EQ(check.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard->get<uint64_t>(key), 2u);
}

TEST_F(DiagnosticsTest, BlueBoatSafetyLeavesRestoreFleetStateOnlyAfterCriticalFaultClears)
{
  auto critical = tree("<SafetyCriticalError diagnostic=\"Navigation/Frequency\" expected_state=\"STALE\"/>");
  auto warning = tree("<SafetyWarning diagnostic=\"Navigation/Frequency\"/>");
  auto ok = tree("<SafetyOk diagnostics=\"Navigation/Frequency\"/>");
  blackboard->set("fleet_safety_branch", true);
  blackboard->set("mission_control", std::string("running"));

  publish({leaf("/robot_a/Navigation/Frequency", DiagnosticStatus::STALE)});
  EXPECT_EQ(critical.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard->get<std::string>("mission_control"), "failed");
  EXPECT_EQ(ok.tickRoot(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(blackboard->get<std::string>("mission_control"), "failed");

  publish({leaf("/robot_a/Navigation/Frequency", DiagnosticStatus::WARN)});
  EXPECT_EQ(critical.tickRoot(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(warning.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard->get<std::string>("mission_control"), "running");

  publish({leaf("/robot_a/Navigation/Frequency", DiagnosticStatus::STALE)});
  EXPECT_EQ(critical.tickRoot(), BT::NodeStatus::SUCCESS);
  publish({leaf("/robot_a/Navigation/Frequency", DiagnosticStatus::OK)});
  EXPECT_EQ(critical.tickRoot(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(ok.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard->get<std::string>("mission_control"), "running");

  blackboard->set("fleet_safety_branch", false);
  blackboard->set("mission_control", std::string("failed"));
  publish({leaf("/robot_a/Navigation/Frequency", DiagnosticStatus::WARN)});
  EXPECT_EQ(warning.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard->get<std::string>("mission_control"), "failed");
  publish({leaf("/robot_a/Navigation/Frequency", DiagnosticStatus::OK)});
  EXPECT_EQ(ok.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard->get<std::string>("mission_control"), "failed");
}

TEST_F(DiagnosticsTest, MissionPolicyUsesConfiguredIdentities)
{
  auto check = tree("<UpdateMissionControlFromSafety critical_diagnostics=\"Sensors/Battery\" "
    "recoverable_diagnostics=\"Navigation/AreaLimit\" stale_error_diagnostics=\"Sensors/Battery\"/>");
  blackboard->set("mission_control", std::string("idle"));
  publish({leaf("/robot_a/Sensors/Battery", DiagnosticStatus::OK, "/ROBOTS/ROBOT_A/Sensors/Battery"), leaf("/robot_a/Navigation/AreaLimit", DiagnosticStatus::OK)});
  check.tickRoot();
  EXPECT_EQ(blackboard->get<std::string>("mission_control"), "idle");
  publish({leaf("/robot_a/Sensors/Battery", DiagnosticStatus::OK, "/ROBOTS/ROBOT_A/Sensors/Battery"), leaf("/robot_a/Navigation/AreaLimit", DiagnosticStatus::ERROR)});
  check.tickRoot();
  EXPECT_EQ(blackboard->get<std::string>("mission_control"), "pause");
  publish({leaf("/robot_a/Sensors/Battery", DiagnosticStatus::OK, "/ROBOTS/ROBOT_A/Sensors/Battery"), leaf("/robot_a/Navigation/AreaLimit", DiagnosticStatus::OK)});
  check.tickRoot();
  EXPECT_EQ(blackboard->get<std::string>("mission_control"), "running");
  blackboard->set("mission_control", std::string("complete"));
  check.tickRoot();
  EXPECT_EQ(blackboard->get<std::string>("mission_control"), "complete");
  publish({leaf("/robot_a/Sensors/Battery", DiagnosticStatus::STALE)});
  check.tickRoot();
  EXPECT_EQ(blackboard->get<std::string>("mission_control"), "failed");
  publish({leaf("/robot_a/Sensors/Battery", DiagnosticStatus::OK)});
  check.tickRoot();
  EXPECT_EQ(blackboard->get<std::string>("mission_control"), "failed");
}

TEST_F(DiagnosticsTest, RecoveryWhileBranchIsNotTickedStartsNewIncident)
{
  auto critical = tree("<SafetyCriticalError diagnostic=\"Sensors/IMU\" track_incident=\"true\"/>");
  const std::string key = "safety_incident_generation:/robot_a/Sensors/IMU";
  publish({leaf("/robot_a/Sensors/IMU", DiagnosticStatus::ERROR)});
  critical.tickRoot();
  EXPECT_EQ(blackboard->get<uint64_t>(key), 1u);
  publish({leaf("/robot_a/Sensors/IMU", DiagnosticStatus::OK)});
  publish({leaf("/robot_a/Sensors/IMU", DiagnosticStatus::ERROR)});
  critical.tickRoot();
  EXPECT_EQ(blackboard->get<uint64_t>(key), 2u);
}

TEST_F(DiagnosticsTest, SafetyOkAlwaysSucceeds)
{
  auto check = tree("<SafetyOk/>");
  publish({});
  EXPECT_EQ(check.tickRoot(), BT::NodeStatus::SUCCESS);
  publish({leaf("/robot_a/Sensors/IMU", DiagnosticStatus::ERROR)});
  EXPECT_EQ(check.tickRoot(), BT::NodeStatus::SUCCESS);
}

TEST_F(DiagnosticsTest, SafetyOkRequiresAllConfiguredDiagnosticsToBeOk)
{
  auto check = tree(
    "<SafetyOk diagnostics=\"Navigation/Frequency,Navigation/OdometryJump,"
    "Navigation/EffectivePoints\"/>");
  const auto sample = [&](const std::string & name, unsigned char level = DiagnosticStatus::OK) {
      return leaf("/robot_a/" + name, level, "/ROBOTS/ROBOT_A/" + name);
    };
  const auto frequency = sample("Navigation/Frequency");
  const auto jump = sample("Navigation/OdometryJump");
  const auto points = sample("Navigation/EffectivePoints");

  publish({frequency, jump, points});
  EXPECT_EQ(check.tickRoot(), BT::NodeStatus::SUCCESS);

  publish({frequency, jump, sample("Navigation/EffectivePoints", DiagnosticStatus::WARN)});
  EXPECT_EQ(check.tickRoot(), BT::NodeStatus::FAILURE);

  publish({frequency, sample("Navigation/OdometryJump", DiagnosticStatus::ERROR), points});
  EXPECT_EQ(check.tickRoot(), BT::NodeStatus::FAILURE);

  publish({jump, points});
  EXPECT_EQ(check.tickRoot(), BT::NodeStatus::FAILURE);

  publish({frequency, jump, points});
  EXPECT_EQ(check.tickRoot(), BT::NodeStatus::SUCCESS);
}

TEST_F(DiagnosticsTest, AbsentDiagnosticsUseStaleCase)
{
  auto error = tree("<SafetyCriticalError diagnostic=\"Sensors/IMU\" expected_state=\"ERROR\"/>");
  auto stale = tree("<SafetyCriticalError diagnostic=\"Sensors/IMU\" expected_state=\"STALE\"/>");
  publish({leaf("/robot_a/Sensors/IMU", DiagnosticStatus::ERROR)});
  EXPECT_EQ(error.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(stale.tickRoot(), BT::NodeStatus::FAILURE);
  publish({leaf("/robot_a/Sensors/IMU", DiagnosticStatus::STALE)});
  EXPECT_EQ(error.tickRoot(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(stale.tickRoot(), BT::NodeStatus::SUCCESS);
  publish({});
  EXPECT_EQ(error.tickRoot(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(stale.tickRoot(), BT::NodeStatus::SUCCESS);
}

TEST_F(DiagnosticsTest, MissionPolicyTreatsAbsentAsStaleWhenConfigured)
{
  auto policy = tree("<UpdateMissionControlFromSafety critical_diagnostics=\"Sensors/IMU\" "
    "stale_error_diagnostics=\"Sensors/IMU\"/>");
  blackboard->set("mission_control", std::string("running"));
  publish({});
  policy.tickRoot();
  EXPECT_EQ(blackboard->get<std::string>("mission_control"), "failed");
}

TEST_F(DiagnosticsTest, ExactPolicyDistinguishesErrorAndStale)
{
  auto check = tree("<UpdateMissionControlFromSafety critical_cases=\"Sensors/IMU|STALE\" "
    "recoverable_cases=\"Sensors/IMU|ERROR\"/>");
  blackboard->set("mission_control", std::string("running"));
  publish({leaf("/robot_a/Sensors/IMU", DiagnosticStatus::ERROR)});
  check.tickRoot();
  EXPECT_EQ(blackboard->get<std::string>("mission_control"), "pause");
  publish({leaf("/robot_a/Sensors/IMU", DiagnosticStatus::OK)});
  check.tickRoot();
  EXPECT_EQ(blackboard->get<std::string>("mission_control"), "running");
  publish({});
  check.tickRoot();
  EXPECT_EQ(blackboard->get<std::string>("mission_control"), "failed");
}

TEST_F(DiagnosticsTest, StateVersionRecordsWarningRecoveryEvenWhenCaseIsNotTicked)
{
  publish({leaf("/robot_a/Sensors/IMU", DiagnosticStatus::WARN)});
  const auto version = monitor->stateVersion("Sensors/IMU");
  publish({leaf("/robot_a/Sensors/IMU", DiagnosticStatus::WARN)});
  EXPECT_EQ(monitor->stateVersion("Sensors/IMU"), version);
  publish({leaf("/robot_a/Sensors/IMU", DiagnosticStatus::OK)});
  publish({leaf("/robot_a/Sensors/IMU", DiagnosticStatus::WARN)});
  EXPECT_GT(monitor->stateVersion("Sensors/IMU"), version);
}

TEST_F(DiagnosticsTest, UnavailableTimerRestartsAfterRecoveryWhileAnotherCaseHasPriority)
{
  auto condition = tree("<DiagnosticsUnavailableFor diagnostics=\"Sensors/GPS,Sensors/ArucoPose\" "
    "seconds=\"0.01\" track_incident=\"true\"/>");
  publish({});
  EXPECT_EQ(condition.tickRoot(), BT::NodeStatus::FAILURE);
  std::this_thread::sleep_for(20ms);
  EXPECT_EQ(condition.tickRoot(), BT::NodeStatus::SUCCESS);
  publish({leaf("/robot_a/Sensors/GPS", DiagnosticStatus::OK)});
  publish({}); // The condition was not ticked during recovery.
  EXPECT_EQ(condition.tickRoot(), BT::NodeStatus::FAILURE);
  std::this_thread::sleep_for(20ms);
  EXPECT_EQ(condition.tickRoot(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(blackboard->get<uint64_t>(
    "safety_incident_generation:/robot_a/Sensors/GPS,Sensors/ArucoPose"), 2u);
}

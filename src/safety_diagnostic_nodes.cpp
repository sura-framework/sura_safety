#include "sura_safety/safety_diagnostic_nodes.hpp"
#include "sura_safety/safety_ask_state.hpp"
#include "sura_safety/critical_safety_state.hpp"

#include <algorithm>
#include <cctype>
#include <memory>
#include <sstream>
#include <vector>

namespace sura_safety
{
namespace
{

std::string trim(std::string value) // remove spaces from the beginning and end of a string
{
  const auto not_space = [](unsigned char c) {
    return !std::isspace(c);
  };

  value.erase(
    value.begin(),
    std::find_if(value.begin(), value.end(), not_space));
  value.erase(
    std::find_if(value.rbegin(), value.rend(), not_space).base(),
    value.end());
  return value;
}

std::vector<std::string> splitCommaList(const std::string & text)
{
  std::vector<std::string> values;
  std::stringstream stream(text);
  std::string item;

  while (std::getline(stream, item, ','))
  {
    item = trim(item);
    if (!item.empty())
    {
      values.push_back(item);
    }
  }

  return values;
}

void appendSummaryValue(
  std::string & summary,
  const std::string & key,
  const std::string & value)
{
  if (value.empty())
  {
    return;
  }

  if (!summary.empty())
  {
    summary += " ";
  }

  summary += key + "=" + value;
}

std::string safetyValueSummary(
  const DiagnosticsMonitor & monitor,
  const std::string & diagnostic_name)
{
  std::string summary;

  appendSummaryValue(
    summary, "current_depth",
    monitor.getValue(diagnostic_name, "current_depth"));
  appendSummaryValue(
    summary, "max_depth",
    monitor.getValue(diagnostic_name, "max_depth"));
  appendSummaryValue(
    summary, "remaining_depth_margin",
    monitor.getValue(diagnostic_name, "remaining_depth_margin"));
  appendSummaryValue(
    summary, "current_altitude",
    monitor.getValue(diagnostic_name, "current_altitude"));
  appendSummaryValue(
    summary, "min_altitude",
    monitor.getValue(diagnostic_name, "min_altitude"));
  appendSummaryValue(
    summary, "remaining_altitude_margin",
    monitor.getValue(diagnostic_name, "remaining_altitude_margin"));
  appendSummaryValue(
    summary, "current_x",
    monitor.getValue(diagnostic_name, "current_x"));
  appendSummaryValue(
    summary, "current_y",
    monitor.getValue(diagnostic_name, "current_y"));
  appendSummaryValue(
    summary, "leak_detected",
    monitor.getValue(diagnostic_name, "leak_detected"));
  appendSummaryValue(
    summary, "has_state",
    monitor.getValue(diagnostic_name, "has_state"));
  appendSummaryValue(
    summary, "age_seconds",
    monitor.getValue(diagnostic_name, "age_seconds"));
  appendSummaryValue(
    summary, "stale_timeout",
    monitor.getValue(diagnostic_name, "stale_timeout"));
  appendSummaryValue(
    summary, "voltage",
    monitor.getValue(diagnostic_name, "voltage"));
  appendSummaryValue(
    summary, "current_draw_a",
    monitor.getValue(diagnostic_name, "current_draw_a"));
  appendSummaryValue(
    summary, "percentage",
    monitor.getValue(diagnostic_name, "percentage"));
  appendSummaryValue(
    summary, "present",
    monitor.getValue(diagnostic_name, "present"));
  appendSummaryValue(
    summary, "frequency_hz",
    monitor.getValue(diagnostic_name, "frequency_hz"));
  appendSummaryValue(
    summary, "sample_count",
    monitor.getValue(diagnostic_name, "sample_count"));
  appendSummaryValue(
    summary, "warn_min_frequency_hz",
    monitor.getValue(diagnostic_name, "warn_min_frequency_hz"));
  appendSummaryValue(
    summary, "error_min_frequency_hz",
    monitor.getValue(diagnostic_name, "error_min_frequency_hz"));

  if (summary.empty())
  {
    return "values=unknown";
  }

  return summary;
}

BT::PortsList diagnosticPorts()
{
  return {
    BT::InputPort<std::string>("diagnostic", "Source identity, relative to the robot or absolute."),
    BT::InputPort<std::string>("expected_state", "ERROR",
      "Diagnostic level: ERROR, STALE (including absent), or ERROR_OR_STALE.")
  };
}

std::string requiredDiagnostic(const BT::TreeNode & node)
{
  const auto input = node.getInput<std::string>("diagnostic");
  if (!input || trim(input.value()).empty())
  {
    throw BT::RuntimeError("Missing diagnostic identity for ", node.name());
  }
  return trim(input.value());
}

bool statusIsError(
  const diagnostic_msgs::msg::DiagnosticStatus & status, bool stale_is_error)
{
  return status.level == diagnostic_msgs::msg::DiagnosticStatus::ERROR ||
    (stale_is_error && status.level == diagnostic_msgs::msg::DiagnosticStatus::STALE);
}

bool matchesErrorCase(
  const BT::TreeNode & node,
  const std::optional<diagnostic_msgs::msg::DiagnosticStatus> & status)
{
  const auto configured_state = node.getInput<std::string>("expected_state");
  const auto expected = configured_state ? configured_state.value() : std::string{"ERROR"};
  if (expected == "ERROR") {
    return status && status->level == diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  }
  if (expected == "STALE") {
    return !status || status->level == diagnostic_msgs::msg::DiagnosticStatus::STALE;
  }
  if (expected == "ERROR_OR_STALE") {
    return !status || statusIsError(*status, true);
  }
  throw BT::RuntimeError("Unknown expected_state: ", expected);
}

bool isSensorUnavailable(
  const DiagnosticsMonitor & monitor,
  const std::string & diagnostic_name)
{
  const auto status = monitor.getStatus(diagnostic_name);
  if (!status)
  {
    return true;
  }

  return status->level == diagnostic_msgs::msg::DiagnosticStatus::ERROR ||
         status->level == diagnostic_msgs::msg::DiagnosticStatus::STALE;
}

void restoreFleetMissionControl(const BT::NodeConfiguration & config)
{
  bool fleet_safety_branch = false;
  config.blackboard->get("fleet_safety_branch", fleet_safety_branch);
  if (fleet_safety_branch) {
    config.blackboard->set("mission_control", std::string{"running"});
  }
}

BT::NodeStatus safetyWarningTick(
  const BT::NodeConfiguration & config,
  const std::string & diagnostic_name)
{
  const auto monitor =
    config.blackboard->get<std::shared_ptr<DiagnosticsMonitor>>(
      "diagnostics_monitor");
  const auto ros_node =
    config.blackboard->get<rclcpp::Node::SharedPtr>("ros_node");
  const auto & name = diagnostic_name;

  if (monitor->isWarn(name))
  {
    const auto value_summary = safetyValueSummary(*monitor, name);

    RCLCPP_WARN(
      ros_node->get_logger(),
      "[sura_safety] Safety WARNING. diagnostic=%s %s",
      name.c_str(),
      value_summary.c_str());

    restoreFleetMissionControl(config);
    return BT::NodeStatus::SUCCESS;
  }

  return BT::NodeStatus::FAILURE;
}

}  // namespace

std::shared_ptr<DiagnosticsMonitor> LimitsSafetyBase::getMonitor(
  const BT::NodeConfiguration & config)
{
  return config.blackboard->get<std::shared_ptr<DiagnosticsMonitor>>(
    "diagnostics_monitor");
}

rclcpp::Node::SharedPtr LimitsSafetyBase::getRosNode(
  const BT::NodeConfiguration & config)
{
  return config.blackboard->get<rclcpp::Node::SharedPtr>("ros_node");
}

// =======================================================
// SafetyError
// =======================================================

SafetyError::SafetyError(
  const std::string & name,
  const BT::NodeConfiguration & config)
: BT::SyncActionNode(name, config)
{
}

BT::PortsList SafetyError::providedPorts()
{
  return diagnosticPorts();
}

const char * SafetyError::main_description()
{
  return "Detects a recoverable safety error and requests mission pause.";
}

BT::NodeStatus SafetyError::tick()
{
  const auto monitor = getMonitor(config());
  const auto ros_node = getRosNode(config());
  const auto diagnostic_name = requiredDiagnostic(*this);
  const auto status = monitor->getStatus(diagnostic_name);
  const bool safety_error = matchesErrorCase(*this, status);

  if (safety_error)
  {
    config().blackboard->set("mission_control", std::string{"pause"});

    const auto value_summary =
      safetyValueSummary(*monitor, diagnostic_name);

    RCLCPP_ERROR(
      ros_node->get_logger(),
      "[sura_safety] Safety ERROR/STALE. diagnostic=%s %s",
      diagnostic_name.c_str(),
      value_summary.c_str());

    return BT::NodeStatus::SUCCESS;
  }

  return BT::NodeStatus::FAILURE;
}


// =======================================================
// SafetyCriticalError
// =======================================================

SafetyCriticalError::SafetyCriticalError(
  const std::string & name,
  const BT::NodeConfiguration & config)
: BT::SyncActionNode(name, config)
{
}

BT::PortsList SafetyCriticalError::providedPorts()
{
  auto ports = diagnosticPorts();
  ports.insert(BT::InputPort<bool>(
    "track_incident", false,
    "Advance the diagnostic incident generation when an error starts."));
  ports.insert(BT::InputPort<bool>(
    "latch_until_reset", false,
    "Keep a critical fault active until it is explicitly reset."));
  return ports;
}

const char * SafetyCriticalError::main_description()
{
  return "Detects a critical safety error and requests mission abort.";
}

BT::NodeStatus SafetyCriticalError::tick()
{
  const auto monitor = getMonitor(config());
  const auto ros_node = getRosNode(config());
  const auto diagnostic_name = requiredDiagnostic(*this);
  const auto status = monitor->getStatus(diagnostic_name);
  const bool safety_error = matchesErrorCase(*this, status);
  std::shared_ptr<CriticalSafetyState> critical_state;
  config().blackboard->get("critical_safety_state", critical_state);
  const bool latch_until_reset = getInput<bool>("latch_until_reset").value();
  const std::string source = monitor->resolveName(diagnostic_name);
  if (latch_until_reset && !critical_state) {
    throw BT::RuntimeError("CriticalSafetyState is required to latch ", diagnostic_name);
  }
  const bool already_latched = latch_until_reset && critical_state->isLatched(source);
  bool new_incident = false;

  if (safety_error)
  {
    if (critical_state)
    {
      const bool stale = !status || status->level == diagnostic_msgs::msg::DiagnosticStatus::STALE;
      std::string reason = "Diagnostic " + diagnostic_name +
        (stale ? " has stopped updating." : " reports an error.");
      const auto detail = status ? trim(status->message) : "Diagnostic is missing";
      if (!detail.empty() && detail != "OK") {reason += " Details: " + detail;}
      if (latch_until_reset) {
        new_incident = critical_state->latch(source, reason);
      } else {
        critical_state->set(diagnostic_name, reason);
      }
    }
  }

  if (getInput<bool>("track_incident").value()) {
    const auto recovery_count = monitor->recoveryCount(diagnostic_name);
    if (recovery_count != last_recovery_count_) {
      incident_active_ = false;
      last_recovery_count_ = recovery_count;
    }
    const std::string key = "safety_incident_generation:" + source;
    if ((latch_until_reset && new_incident) ||
      (!latch_until_reset && safety_error && !incident_active_))
    {
      uint64_t generation = 0;
      config().blackboard->get(key, generation);
      config().blackboard->set(key, generation + 1);
    } else if (already_latched) {
      uint64_t generation = 0;
      if (!config().blackboard->get(key, generation)) {
        config().blackboard->set(key, uint64_t{1});
      }
    }
    if (!latch_until_reset) {incident_active_ = safety_error;}
  }

  if (safety_error || already_latched)
  {
    config().blackboard->set("mission_control", std::string{"failed"});

    if (safety_error) {
      const auto value_summary = safetyValueSummary(*monitor, diagnostic_name);
      RCLCPP_ERROR(
        ros_node->get_logger(),
        "[sura_safety] Safety CRITICAL ERROR/STALE. diagnostic=%s %s",
        diagnostic_name.c_str(), value_summary.c_str());
    }

    return BT::NodeStatus::SUCCESS;
  }

  if (critical_state) {critical_state->clear(diagnostic_name);}

  return BT::NodeStatus::FAILURE;
}

// =======================================================
// SafetyErrorAsk
// =======================================================

SafetyErrorAsk::SafetyErrorAsk(
  const std::string & name, const BT::NodeConfiguration & config)
: BT::SyncActionNode(name, config)
{
}

BT::PortsList SafetyErrorAsk::providedPorts()
{
  return diagnosticPorts();
}

const char * SafetyErrorAsk::main_description()
{
  return "Pauses the mission on a diagnostic ERROR until an intervention is resolved.";
}

BT::NodeStatus SafetyErrorAsk::tick()
{
  const auto monitor = getMonitor(config());
  const auto diagnostic_name = requiredDiagnostic(*this);
  const auto source = monitor->resolveName(diagnostic_name);
  const auto state = config().blackboard->get<std::shared_ptr<SafetyAskState>>("safety_ask_state");
  const auto status = monitor->getStatus(diagnostic_name);
  if (!matchesErrorCase(*this, status))
  {
    state->rearm(source);
    return BT::NodeStatus::FAILURE;
  }

  if (state->blocked_sources.count(source) != 0)
  {
    config().blackboard->set("mission_control", std::string{"failed"});
    return BT::NodeStatus::SUCCESS;
  }
  std::string detail = status ? status->message : "Diagnostic is missing";
  for (const auto & value : status ? status->values : std::vector<diagnostic_msgs::msg::KeyValue>{}) {
    detail += " " + value.key + "=" + value.value;
  }
  if (state->activate(source, detail))
  {
    RCLCPP_ERROR(
      getRosNode(config())->get_logger(),
      "[sura_safety] Safety decision required. diagnostic=%s %s",
      diagnostic_name.c_str(), detail.c_str());
  }
  if (state->active_source == source)
  {
    config().blackboard->set("mission_control", std::string{"ask"});
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::FAILURE;
}


// =======================================================
// SafetyWarning
// =======================================================

SafetyWarning::SafetyWarning(
  const std::string & name,
  const BT::NodeConfiguration & config)
: BT::SyncActionNode(name, config)
{
}

BT::PortsList SafetyWarning::providedPorts()
{
  return {BT::InputPort<std::string>(
    "diagnostic", "Source identity, relative to the robot or absolute.")};
}

const char * SafetyWarning::main_description()
{
  return "Detects a safety warning condition for mission awareness.";
}

BT::NodeStatus SafetyWarning::tick()
{
  return safetyWarningTick(
    config(),
    requiredDiagnostic(*this));
}


// =======================================================
// DiagnosticsUnavailableFor
// =======================================================

DiagnosticsUnavailableFor::DiagnosticsUnavailableFor(
  const std::string & name,
  const BT::NodeConfiguration & config)
: BT::SyncActionNode(name, config)
{
}

BT::PortsList DiagnosticsUnavailableFor::providedPorts()
{
  return {
    BT::InputPort<std::string>(
      "diagnostics",
      "Comma-separated source identities that must all be unavailable."),
    BT::InputPort<double>(
      "seconds",
      "Minimum duration that the diagnostics must remain unavailable, in seconds."),
    BT::InputPort<bool>(
      "track_incident", false,
      "Advance the incident generation when the unavailable condition starts.")
  };
}

const char * DiagnosticsUnavailableFor::main_description()
{
  return "Checks whether selected diagnostics have been unavailable for a required duration.";
}

BT::NodeStatus DiagnosticsUnavailableFor::tick()
{
  const auto monitor = getMonitor(config());
  const auto ros_node = getRosNode(config());
  auto diagnostics_text = getInput<std::string>("diagnostics");
  auto seconds = getInput<double>("seconds");

  if (!diagnostics_text)
  {
    RCLCPP_ERROR(
      ros_node->get_logger(),
      "[sura_safety] DiagnosticsUnavailableFor requires diagnostics input");
    condition_active_ = false;
    return BT::NodeStatus::FAILURE;
  }

  const auto diagnostics = splitCommaList(diagnostics_text.value());
  if (diagnostics.empty())
  {
    RCLCPP_ERROR(
      ros_node->get_logger(),
      "[sura_safety] DiagnosticsUnavailableFor received empty diagnostics input");
    condition_active_ = false;
    return BT::NodeStatus::FAILURE;
  }

  uint64_t recovery_count = 0;
  for (const auto & diagnostic : diagnostics) {recovery_count += monitor->recoveryCount(diagnostic);}
  if (recovery_count != last_recovery_count_) {
    condition_active_ = false;
    reported_ = false;
    last_recovery_count_ = recovery_count;
  }

  bool all_unavailable = true;
  std::string unavailable_summary;
  for (const auto & diagnostic : diagnostics)
  {
    const auto & diagnostic_name = diagnostic;
    if (!isSensorUnavailable(*monitor, diagnostic_name))
    {
      all_unavailable = false;
      break;
    }

    if (!unavailable_summary.empty())
    {
      unavailable_summary += ",";
    }
    unavailable_summary += diagnostic;
  }

  if (!all_unavailable)
  {
    condition_active_ = false;
    reported_ = false;
    return BT::NodeStatus::FAILURE;
  }

  const auto now = ros_node->now();
  if (!condition_active_)
  {
    condition_active_ = true;
    condition_start_time_ = now;
    return BT::NodeStatus::FAILURE;
  }

  const double timeout = seconds && seconds.value() > 0.0 ?
    seconds.value() : 10.0;
  const double elapsed = (now - condition_start_time_).seconds();
  if (elapsed < timeout)
  {
    return BT::NodeStatus::FAILURE;
  }

  if (!reported_)
  {
    if (getInput<bool>("track_incident").value()) {
      const std::string key = "safety_incident_generation:" +
        monitor->resolveName(diagnostics_text.value());
      uint64_t generation = 0;
      config().blackboard->get(key, generation);
      config().blackboard->set(key, generation + 1);
    }
    RCLCPP_ERROR(
      ros_node->get_logger(),
      "[sura_safety] Safety ERROR. sensors unavailable for %.3fs: %s",
      elapsed,
      unavailable_summary.c_str());
    reported_ = true;
  }
  return BT::NodeStatus::SUCCESS;
}


// =======================================================
// SafetyOk
// =======================================================

SafetyOk::SafetyOk(
  const std::string & name,
  const BT::NodeConfiguration & config)
: BT::SyncActionNode(name, config)
{
}

BT::PortsList SafetyOk::providedPorts()
{
  return {
    BT::InputPort<std::string>("diagnostics", "",
      "Comma-separated diagnostics that must all report OK.")
  };
}

const char * SafetyOk::main_description()
{
  return "Returns SUCCESS when all configured diagnostics report OK.";
}

BT::NodeStatus SafetyOk::tick()
{
  const auto diagnostics = getInput<std::string>("diagnostics");
  if (diagnostics && !diagnostics.value().empty()) {
    const auto monitor = config().blackboard->get<std::shared_ptr<DiagnosticsMonitor>>(
      "diagnostics_monitor");
    for (const auto & diagnostic : splitCommaList(diagnostics.value())) {
      const auto status = monitor->getStatus(diagnostic);
      if (!status || status->level != diagnostic_msgs::msg::DiagnosticStatus::OK) {
        return BT::NodeStatus::FAILURE;
      }
    }
  }
  restoreFleetMissionControl(config());
  return BT::NodeStatus::SUCCESS;
}


// =======================================================
// UpdateMissionControlFromSafety
// =======================================================

UpdateMissionControlFromSafety::UpdateMissionControlFromSafety(
  const std::string & name,
  const BT::NodeConfiguration & config)
: BT::SyncActionNode(name, config)
{
}

BT::PortsList UpdateMissionControlFromSafety::providedPorts()
{
  return {
    BT::InputPort<std::string>("critical_diagnostics", "", "Comma-separated diagnostics whose ERROR aborts the mission."),
    BT::InputPort<std::string>("recoverable_diagnostics", "", "Comma-separated diagnostics whose ERROR pauses the mission."),
    BT::InputPort<std::string>("stale_error_diagnostics", "", "Diagnostics whose STALE also counts as ERROR."),
    BT::InputPort<std::string>("critical_cases", "", "Exact diagnostic|ERROR or diagnostic|STALE cases that abort."),
    BT::InputPort<std::string>("recoverable_cases", "", "Exact diagnostic|ERROR or diagnostic|STALE cases that pause.")
  };
}

const char * UpdateMissionControlFromSafety::main_description()
{
  return "Updates mission control state according to active safety diagnostics.";
}

BT::NodeStatus UpdateMissionControlFromSafety::tick()
{
  const auto monitor = getMonitor(config());
  const auto text_input = [&](const std::string & port) {
    const auto value = getInput<std::string>(port);
    return value ? value.value() : std::string{};
  };
  const auto stale_errors = splitCommaList(text_input("stale_error_diagnostics"));
  const auto has_error = [&](const std::string & identity) {
    const auto status = monitor->getStatus(identity);
    const bool stale_is_error = std::find(stale_errors.begin(), stale_errors.end(), identity) !=
      stale_errors.end();
    return status ? statusIsError(*status, stale_is_error) : stale_is_error;
  };
  const auto any_exact_case = [&](const std::string & port) {
    const auto input = getInput<std::string>(port);
    for (const auto & rule : splitCommaList(input ? input.value() : std::string{})) {
      const auto separator = rule.rfind('|');
      if (separator == std::string::npos) {throw BT::RuntimeError("Invalid safety case: ", rule);}
      const auto status = monitor->getStatus(rule.substr(0, separator));
      const auto state = rule.substr(separator + 1);
      if (state == "ERROR") {
        if (status && status->level == diagnostic_msgs::msg::DiagnosticStatus::ERROR) {return true;}
      } else if (state == "STALE") {
        if (!status || status->level == diagnostic_msgs::msg::DiagnosticStatus::STALE) {return true;}
      } else {throw BT::RuntimeError("Invalid safety case state: ", state);}
    }
    return false;
  };
  if (any_exact_case("critical_cases")) {
    config().blackboard->set("mission_control", std::string{"failed"});
    return BT::NodeStatus::SUCCESS;
  }
  for (const auto & identity : splitCommaList(text_input("critical_diagnostics")))
  {
    if (has_error(identity))
    {
      config().blackboard->set("mission_control", std::string{"failed"});
      return BT::NodeStatus::SUCCESS;
    }
  }
  const auto critical_state =
    config().blackboard->get<std::shared_ptr<CriticalSafetyState>>("critical_safety_state");
  if (critical_state && critical_state->hasLatched()) {
    config().blackboard->set("mission_control", std::string{"failed"});
    return BT::NodeStatus::SUCCESS;
  }
  const auto ask_state = config().blackboard->get<std::shared_ptr<SafetyAskState>>("safety_ask_state");
  if (!ask_state->blocked_sources.empty())
  {
    config().blackboard->set("mission_control", std::string{"failed"});
    return BT::NodeStatus::SUCCESS;
  }
  if (ask_state->pending())
  {
    config().blackboard->set("safety_pause_active", false);
    safety_paused_ = false;
    config().blackboard->set("mission_control", std::string{"ask"});
    return BT::NodeStatus::SUCCESS;
  }

  if (any_exact_case("recoverable_cases")) {
    config().blackboard->set("safety_pause_active", true);
    safety_paused_ = true;
    config().blackboard->set("mission_control", std::string{"pause"});
    return BT::NodeStatus::SUCCESS;
  }
  for (const auto & identity : splitCommaList(text_input("recoverable_diagnostics")))
  {
    if (has_error(identity))
    {
      config().blackboard->set("safety_pause_active", true);
      safety_paused_ = true;
      config().blackboard->set("mission_control", std::string{"pause"});
      return BT::NodeStatus::SUCCESS;
    }
  }

  std::string current;
  config().blackboard->get("mission_control", current);
  config().blackboard->set("safety_pause_active", false);
  bool fleet_safety_branch = false;
  config().blackboard->get("fleet_safety_branch", fleet_safety_branch);
  if (fleet_safety_branch) {
    config().blackboard->set("mission_control", std::string{"running"});
  } else if (safety_paused_ && current == "pause") {
    config().blackboard->set("mission_control", std::string{"running"});
  } else if (current.empty()) {
    config().blackboard->set("mission_control", std::string{"idle"});
  }
  safety_paused_ = false;
  return BT::NodeStatus::SUCCESS;
}

}  // namespace sura_safety

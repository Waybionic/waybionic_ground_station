#include "waybionic_rviz_plugins/ros_diagnostics_source.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <diagnostic_msgs/msg/key_value.hpp>

namespace waybionic_rviz_plugins
{
namespace
{

constexpr std::chrono::seconds kStaleAfter{5};

bool isStale(const std::chrono::steady_clock::time_point received_at)
{
  return std::chrono::steady_clock::now() - received_at > kStaleAfter;
}

DiagnosticStatus mapLevel(const unsigned char level)
{
  switch (level) {
    case diagnostic_msgs::msg::DiagnosticStatus::OK:
      return DiagnosticStatus::Ok;
    case diagnostic_msgs::msg::DiagnosticStatus::WARN:
      return DiagnosticStatus::Warn;
    case diagnostic_msgs::msg::DiagnosticStatus::ERROR:
      return DiagnosticStatus::Fault;
    case diagnostic_msgs::msg::DiagnosticStatus::STALE:
      return DiagnosticStatus::Stale;
    default:
      return DiagnosticStatus::Warn;
  }
}

std::string lowerCopy(std::string value)
{
  std::transform(value.begin(), value.end(), value.begin(), [](const unsigned char character) {
    return static_cast<char>(std::tolower(character));
  });
  return value;
}

bool hasContent(const std::string & value)
{
  return !value.empty();
}

DiagnosticMessage toDiagnosticMessage(
  const diagnostic_msgs::msg::DiagnosticStatus & status,
  const rclcpp::Time & timestamp)
{
  std::optional<std::string> value;
  std::optional<std::string> unit;

  for (const auto & key_value : status.values) {
    const auto key = lowerCopy(key_value.key);
    if (key == "value") {
      value = key_value.value;
      continue;
    }
    if (key == "unit") {
      unit = key_value.value;
      continue;
    }
    if (!value.has_value() && hasContent(key_value.value)) {
      value = key_value.value;
      unit = key_value.key;
    }
  }

  const auto normalized_status = mapLevel(status.level);
  std::optional<std::string> alert_message;
  if (normalized_status != DiagnosticStatus::Ok && hasContent(status.message)) {
    alert_message = status.message;
  }

  return {
    status.name,
    normalized_status,
    timestamp,
    value,
    unit,
    alert_message,
  };
}

}  // namespace

RosDiagnosticsSource::RosDiagnosticsSource(
  rclcpp::Node::SharedPtr node,
  std::string diagnostics_topic)
: node_(std::move(node)),
  diagnostics_topic_(std::move(diagnostics_topic)),
  state_(std::make_shared<SharedState>())
{
  // The callback captures the state by value rather than `this`, so the source
  // object can be destroyed while a callback is still running.
  auto state = state_;
  subscription_ = node_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    diagnostics_topic_,
    rclcpp::QoS(10),
    [state](diagnostic_msgs::msg::DiagnosticArray::SharedPtr message) {
      handleMessage(state, *message);
    });
}

RosDiagnosticsSource::~RosDiagnosticsSource()
{
  stop();
}

void RosDiagnosticsSource::stop()
{
  // Dropping our handle removes the subscription from the executor. rclcpp keeps
  // the underlying subscription alive for the duration of a callback that has
  // already been dispatched, so this never tears out running work.
  subscription_.reset();

  if (!state_) {
    return;
  }

  // Retiring under the lock means a callback that is mid-write completes first,
  // and any later dispatch of an already-queued message becomes a no-op. The
  // wait is bounded by merging one message, so the UI thread is not blocked.
  std::lock_guard<std::mutex> lock(state_->mutex);
  state_->active = false;
}

bool RosDiagnosticsSource::isStopped() const
{
  if (!state_) {
    return true;
  }
  std::lock_guard<std::mutex> lock(state_->mutex);
  return !state_->active;
}

std::string RosDiagnosticsSource::sourceName() const
{
  return "ROS " + diagnostics_topic_;
}

std::string RosDiagnosticsSource::connectionStatus(const rclcpp::Time & /*now*/) const
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  if (!state_->has_received) {
    return "Waiting for " + diagnostics_topic_;
  }

  if (isStale(state_->last_received_at)) {
    return "No recent messages on " + diagnostics_topic_;
  }

  return "Connected to " + diagnostics_topic_;
}

std::vector<DiagnosticMessage> RosDiagnosticsSource::messages(const rclcpp::Time & now) const
{
  std::lock_guard<std::mutex> lock(state_->mutex);
  if (!state_->has_received) {
    return {{
      "diagnostics.topic",
      DiagnosticStatus::Stale,
      now,
      std::nullopt,
      std::nullopt,
      "Live diagnostics mode active; waiting for " + diagnostics_topic_ + " messages",
    }};
  }

  std::vector<DiagnosticMessage> messages;
  messages.reserve(state_->rows.size());
  for (const auto & row : state_->rows) {
    messages.push_back(row.message);
    auto & message = messages.back();
    if (isStale(row.received_at) &&
      (message.status == DiagnosticStatus::Ok || message.status == DiagnosticStatus::Warn))
    {
      message.status = DiagnosticStatus::Stale;
      message.alert_message = "No recent update from " + diagnostics_topic_;
    }
  }
  return messages;
}

void RosDiagnosticsSource::handleMessage(
  const std::shared_ptr<SharedState> & state,
  const diagnostic_msgs::msg::DiagnosticArray & message)
{
  rclcpp::Time timestamp(message.header.stamp, RCL_SYSTEM_TIME);
  if (timestamp.nanoseconds() == 0) {
    timestamp = rclcpp::Clock(RCL_SYSTEM_TIME).now();
  }
  const auto received_at = std::chrono::steady_clock::now();

  std::vector<DiagnosticMessage> normalized_messages;
  normalized_messages.reserve(message.status.size());
  for (const auto & status : message.status) {
    normalized_messages.push_back(toDiagnosticMessage(status, timestamp));
  }

  std::lock_guard<std::mutex> lock(state->mutex);
  if (!state->active) {
    return;
  }
  for (auto & normalized : normalized_messages) {
    const auto row = std::find_if(
      state->rows.begin(), state->rows.end(), [&normalized](const Row & existing) {
        return existing.message.signal_name == normalized.signal_name;
      });
    if (row == state->rows.end()) {
      state->rows.push_back({std::move(normalized), received_at});
    } else {
      *row = {std::move(normalized), received_at};
    }
  }
  state->last_received_at = received_at;
  state->has_received = true;
}

}  // namespace waybionic_rviz_plugins

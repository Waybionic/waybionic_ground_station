#include <gtest/gtest.h>

#include <string>

#include "waybionic_rviz_plugins/diagnostics_contract.hpp"

namespace waybionic_rviz_plugins
{
namespace
{

DiagnosticMessage message(const std::string & signal, const DiagnosticStatus status)
{
  DiagnosticMessage result;
  result.signal_name = signal;
  result.status = status;
  result.value = "81.5";
  result.unit = "C";
  result.alert_message = "sensor text";
  return result;
}

TEST(AlertText, KeepsTheShortWordingForTheStatusItDescribes)
{
  EXPECT_EQ(alertText(message("board.temperature", DiagnosticStatus::Fault)),
    "FAULT - Board temperature high: 81.5 C");
  EXPECT_EQ(alertText(message("imu.heartbeat", DiagnosticStatus::Stale)),
    "STALE - IMU heartbeat timeout");
}

TEST(AlertText, NeverShowsAnotherStatusAsAFaultOrATimeout)
{
  EXPECT_EQ(alertText(message("board.temperature", DiagnosticStatus::Stale)),
    "STALE - board.temperature: sensor text");
  EXPECT_EQ(alertText(message("board.temperature", DiagnosticStatus::Warn)),
    "WARN - board.temperature: sensor text");
  EXPECT_EQ(alertText(message("imu.heartbeat", DiagnosticStatus::Fault)),
    "FAULT - imu.heartbeat: sensor text");
}

TEST(AlertText, MarksMissingText)
{
  DiagnosticMessage bare = message("board.temperature", DiagnosticStatus::Fault);
  bare.value.reset();
  bare.unit = "";
  EXPECT_EQ(alertText(bare), "FAULT - Board temperature high: - -");
  DiagnosticMessage silent = message("motor_1.current", DiagnosticStatus::Fault);
  silent.alert_message.reset();
  EXPECT_EQ(alertText(silent), "FAULT - motor_1.current: -");
}

}  // namespace
}  // namespace waybionic_rviz_plugins

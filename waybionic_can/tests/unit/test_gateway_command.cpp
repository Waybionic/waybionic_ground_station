// The simulated gateway must send exactly the command that was typed, or none at all.

#include <gtest/gtest.h>

#include <sstream>
#include <string>

#include "sim/GatewayCommand.h"

namespace waybionic
{
namespace
{

// The frame a command line builds, or "rejected".
std::string built(const std::string & line)
{
  std::istringstream in(line);
  std::string verb;
  in >> verb;
  Frame frame;
  if (!buildCommand(verb, in, frame)) {
    return "rejected";
  }
  char text[21];
  mks::formatFrame(frame, text, sizeof(text));
  return text;
}

std::string expected(const bool ok, const Frame & frame)
{
  EXPECT_TRUE(ok);
  char text[21];
  mks::formatFrame(frame, text, sizeof(text));
  return text;
}

TEST(GatewayCommand, BuildsTheTypedCommand)
{
  Frame frame;
  EXPECT_EQ(built("move 2 -4000 60 5"), expected(mks::absoluteAxis(2, -4000, 60, 5, frame), frame));
  EXPECT_EQ(built("mode 2"), expected(mks::setMode(2, mks::kModeSrVfoc, frame), frame));
  EXPECT_EQ(built("mode 2 4"), expected(mks::setMode(2, 4, frame), frame));
  EXPECT_EQ(built("enable 2  "), expected(mks::enable(2, true, frame), frame));
  EXPECT_EQ(built("enable 2 0"), expected(mks::enable(2, false, frame), frame));
  EXPECT_EQ(built("response 2 1 0"), expected(mks::setResponse(2, true, false, frame), frame));
  EXPECT_EQ(built("heartbeat 2 4294967295"),
    expected(mks::setHeartbeat(2, 4294967295U, frame), frame));
  EXPECT_EQ(built("raw 002#3134"), "002#3134");
}

TEST(GatewayCommand, RejectsNumbersThatWouldWrapIntoAnotherCommand)
{
  // 4294967356 is 2^32 + 60: it would wrap to an axis of 60 or a speed of 60 rpm.
  EXPECT_EQ(built("move 2 4294967356 60 5"), "rejected");
  EXPECT_EQ(built("move 2 100 4294967356 5"), "rejected");
  EXPECT_EQ(built("move 2 100 60 4294967301"), "rejected");
  EXPECT_EQ(built("heartbeat 2 4294967296"), "rejected");
  EXPECT_EQ(built("heartbeat 2 -1"), "rejected");
  EXPECT_EQ(built("read 2048"), "rejected");
}

TEST(GatewayCommand, RejectsUnreadableOptionalArguments)
{
  // "enable 2 on" must not be read as "enable 2 0", which releases the motor.
  EXPECT_EQ(built("enable 2 on"), "rejected");
  EXPECT_EQ(built("enable 2 2"), "rejected");
  EXPECT_EQ(built("mode 2 vfoc"), "rejected");
  EXPECT_EQ(built("response 2 1 7"), "rejected");
}

TEST(GatewayCommand, RejectsMalformedRawFrames)
{
  EXPECT_EQ(built("raw +02#3134"), "rejected");
  EXPECT_EQ(built("raw 002#+1-2"), "rejected");
  EXPECT_EQ(built("raw 800#31"), "rejected");
  EXPECT_EQ(built("raw 002#313"), "rejected");
}

}  // namespace
}  // namespace waybionic

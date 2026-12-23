// Text commands of the simulated gateway, turned into MKS frames. No I/O.
#pragma once

#include <stdint.h>

#include <istream>
#include <limits>
#include <string>

#include "common/Candump.h"
#include "common/MksFrame.h"

namespace waybionic
{

// Read a whole number within [min, max]. Checking before the value is narrowed keeps an
// out-of-range one from wrapping into a valid but different command.
inline bool readNumber(std::istream & in, const int64_t min, const int64_t max, int64_t & out)
{
  int64_t value = 0;
  if (!(in >> value) || value < min || value > max) {
    return false;
  }
  out = value;
  return true;
}

// The same for a last argument that may be left out, which keeps the default already in out.
inline bool readOptionalNumber(
  std::istream & in, const int64_t min, const int64_t max, int64_t & out)
{
  return (in >> std::ws).eof() || readNumber(in, min, max, out);
}

// Returns false for unknown or malformed commands and out-of-range values.
inline bool buildCommand(const std::string & verb, std::istream & in, Frame & out)
{
  constexpr int64_t kInt32Min = std::numeric_limits<int32_t>::min();
  constexpr int64_t kInt32Max = std::numeric_limits<int32_t>::max();
  if (verb == "raw") {
    std::string text;
    return static_cast<bool>(in >> text) && parseCandump(text.c_str(), out);
  }
  int64_t id = 0;
  if (!readNumber(in, 0, kMaxStandardCanId, id)) {
    return false;
  }
  const uint16_t can_id = static_cast<uint16_t>(id);
  int64_t a = 0, b = 0, c = 0;
  if (verb == "mode") {
    a = mks::kModeSrVfoc;
    return readOptionalNumber(in, 0, 255, a) && mks::setMode(can_id, static_cast<uint8_t>(a), out);
  }
  if (verb == "enable") {
    a = 1;
    return readOptionalNumber(in, 0, 1, a) && mks::enable(can_id, a != 0, out);
  }
  if (verb == "move") {
    return readNumber(in, kInt32Min, kInt32Max, a) && readNumber(in, kInt32Min, kInt32Max, b) &&
           readNumber(in, kInt32Min, kInt32Max, c) &&
           mks::absoluteAxis(
      can_id, static_cast<int32_t>(a), static_cast<int32_t>(b), static_cast<int32_t>(c), out);
  }
  if (verb == "read") {
    return mks::readEncoder(can_id, out);
  }
  if (verb == "response") {
    return readNumber(in, 0, 1, a) && readNumber(in, 0, 1, b) &&
           mks::setResponse(can_id, a != 0, b != 0, out);
  }
  if (verb == "heartbeat") {
    return readNumber(in, 0, std::numeric_limits<uint32_t>::max(), a) &&
           mks::setHeartbeat(can_id, static_cast<uint32_t>(a), out);
  }
  if (verb == "estop") {
    return mks::emergencyStop(can_id, out);
  }
  return false;
}

}  // namespace waybionic

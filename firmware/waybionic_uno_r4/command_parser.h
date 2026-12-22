// Serial command parsing for waybionic_uno_r4.ino. Plain C++ with no Arduino calls, so
// waybionic_hardware/test/test_uno_r4_commands.py can run it on a computer.
#pragma once

#include <math.h>
#include <stddef.h>
#include <stdlib.h>

// Collects one line at a time. A line that is too long is dropped up to its newline, so its
// tail is never run as a command.
class LineReader
{
public:
  enum Result { NONE, LINE, TOO_LONG };

  Result add(char incoming)
  {
    if (incoming == '\r')
    {
      return NONE;
    }
    if (incoming == '\n')
    {
      const bool complete = !discarding && length > 0;
      buffer[length] = '\0';
      length = 0;
      discarding = false;
      return complete ? LINE : NONE;
    }
    if (discarding)
    {
      return NONE;
    }
    if (length == sizeof(buffer) - 1)
    {
      discarding = true;
      return TOO_LONG;
    }
    buffer[length++] = incoming;
    return NONE;
  }

  char * line() { return buffer; }

private:
  char buffer[128];
  size_t length = 0;
  bool discarding = false;
};

// atof and strtoul read garbage as 0, which is a valid angle for three of the servos and, as a
// duration, the fastest move. These accept only a whole, finite number.
inline bool parseNumber(const char * text, float & value)
{
  char * end;
  value = strtod(text, &end);
  return end != text && *end == '\0' && isfinite(value);
}

inline bool parseWholeNumber(const char * text, unsigned long & value)
{
  if (*text < '0' || *text > '9')
  {
    return false;
  }
  char * end;
  value = strtoul(text, &end, 10);
  return *end == '\0';
}

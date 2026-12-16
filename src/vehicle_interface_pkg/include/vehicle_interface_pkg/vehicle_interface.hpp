#pragma once

#include <algorithm>
#include <cstdint>
#include <cmath>
#include <optional>

enum class LinkGoal {IDLE, FLYING, LANDING};

inline const char * to_string(LinkGoal g)
{
  switch (g) {
    case LinkGoal::IDLE:
      return "IDLE";
    case LinkGoal::FLYING:
      return "FLYING";
    case LinkGoal::LANDING:
      return "LANDING";
  }

  return "UNKNOWN";
}

struct NedPoint
{
  float x{0.F};   //North
  float y{0.F};   //East
  float z{0.F};   //Down (positive)
};


struct EnuPoint
{
  float x{0.F};   //East
  float y{0.F};   //North
  float z{0.F};   //Up (positive)
};


enum class Freshness {NEVER_SEEN, FRESH, STALE};

struct StreamWatch
{
  std::optional<uint64_t> last_seen_tick {};

  void mark_seen(uint64_t tick)
  {
    last_seen_tick = tick;
  }

  Freshness check(uint64_t current_tick, uint64_t max_age) const
  {
    if (!last_seen_tick.has_value()) {return Freshness::NEVER_SEEN;}
    if (current_tick - *last_seen_tick <= max_age) {
      return Freshness::FRESH;
    } else {
      return Freshness::STALE;
    }
  }
};



struct TargetBearing
{
  float bearing_rad;
  float center_x;
  float image_width;
};

inline std::optional<TargetBearing> make_target_bearing(
    float center_x,
    float image_width,
    float hfov_rad
  )
{
  if(!(image_width > 0.0F))                             { return std::nullopt; }
  if(!(hfov_rad > 0.0F) || !(hfov_rad < 3.14159276F))   { return std::nullopt; }
  if(!(center_x >= 0.0F) || !(center_x <= image_width)) { return std::nullopt; }

  const float half_w = image_width * 0.5F;
  const float f_pix  = half_w / std::tan(hfov_rad * 0.5F);

  return TargetBearing{ std::atan((center_x - half_w) / f_pix), center_x, image_width };
}


inline float yaw_rate_for_bearing(
  float bearing_rad, float gain, float deadband_rad, float max_rate
)
{
  if (!(std::fabs(bearing_rad) > deadband_rad)) { return 0.0F; }
  return std::clamp(gain * bearing_rad, -max_rate, max_rate);
}


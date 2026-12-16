#pragma once

#include <stdexcept>

enum class State {SEARCH, TRACK};

enum class Event {TARGET_CONFIRMED, TARGET_LOST, NO_EVENT};


inline State next_state(State current, Event e)
{
  switch (current) {
    case State::SEARCH:
      if (e == Event::TARGET_CONFIRMED) {return State::TRACK;}
      return current;

    case State::TRACK:
      if (e == Event::TARGET_LOST) {return State::SEARCH;}
      return current;
  }

  return current;   // unreachable but keeps compiler quiet.
}

inline const char * to_string(State s)
{
  switch (s) {
    case State::SEARCH:
      return "SEARCH";
    case State::TRACK:
      return "TRACK";
  }

  return "UNKNOWN";
}

struct TargetObs
{
  float center_x     {0.F};
  float center_y     {0.F};
  float size_x       {0.F};
  float size_y       {0.F};
  float score        {0.F};
  float image_width  {0.F};
  float image_height {0.F};
};

class FrameFilter
{
public:
  FrameFilter(int frames_to_confirm, int frames_to_drop)
  : n_(frames_to_confirm), m_(frames_to_drop)
  {
    if (n_ < 1 || m_ < 1) {
      throw std::invalid_argument("FrameFilter: frames_to_confirm and frames_to_drop must be >= 1");
    }
  }

  Event check_validity(bool is_valid_frame)
  {

    if (is_valid_frame) {
      ++confirm_counter_;
      drop_counter_ = 0;
    } else {
      ++drop_counter_;
      confirm_counter_ = 0;
    }


    if (confirm_counter_ >= n_ && !present_) {
      present_ = true;
      confirm_counter_ = 0;
      return Event::TARGET_CONFIRMED;

    } else if (drop_counter_ >= m_ && present_) {
      present_ = false;
      drop_counter_ = 0;
      return Event::TARGET_LOST;
    }


    return Event::NO_EVENT;

  }

private:
  int n_;   // Amount of frames needed to confirm a state. Must be > 1
  int m_;   // Amount of frames needed to release a state. Must be > 1

  int confirm_counter_ {0};
  int drop_counter_ {0};

  bool present_ {false};
};

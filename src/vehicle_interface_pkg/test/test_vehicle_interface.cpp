#include <gtest/gtest.h>
#include <array>

#include "vehicle_interface_pkg/vehicle_interface.hpp"


TEST(VehicleInterfaceTest, DuringFlight)
{   
    uint64_t tick = 3;
    uint64_t max_age = 4;

    StreamWatch test_watch;
    test_watch.mark_seen(tick);
    ++tick; // age == 1
    ++tick; // age == 2
    ASSERT_EQ(test_watch.check(tick, max_age), Freshness::FRESH);  // 2 <= max_age: True -> Fresh
    ++tick; // age == 3
    ++tick; // age == 4
    ASSERT_EQ(test_watch.check(tick, max_age), Freshness::FRESH);  // 4 <= max_age: True -> Fresh  
    ++tick;  // age == 5
    ++tick;  // age == 6
    ASSERT_EQ(test_watch.check(tick, max_age), Freshness::STALE);  // 6 <= max_age: False -> Stale

}


TEST(VehicleInterfaceTest, NotStartedEdgeCase)
{
    uint64_t tick = 1;
    StreamWatch test_watch;
    uint64_t max_age = 6;

    // no marked seen -> !has_value: True -> Never Seen
    ASSERT_EQ(test_watch.check(tick, max_age), Freshness::NEVER_SEEN);

}
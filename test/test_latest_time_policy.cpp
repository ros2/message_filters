// Copyright 2008, Willow Garage, Inc. All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the Willow Garage nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>
#include <thread>
#include <vector>

#include <rclcpp/clock.hpp>
#include <rclcpp/duration.hpp>
#include <rclcpp/executors.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/parameter.hpp>
#include <rclcpp/parameter_client.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp/time_source.hpp>
#include <rclcpp/utilities.hpp>
#include "message_filters/synchronizer.hpp"
#include "message_filters/sync_policies/latest_time.hpp"

#include "rosgraph_msgs/msg/clock.hpp"

namespace
{

struct Header
{
  rclcpp::Time stamp;
};

struct Msg
{
  Header header;
  size_t data;
};
typedef std::shared_ptr<Msg> MsgPtr;
typedef std::shared_ptr<Msg const> MsgConstPtr;

class Helper
{
public:
  Helper()
  {
  }

  void cb(const MsgConstPtr & p, const MsgConstPtr & q, const MsgConstPtr & r)
  {
    EXPECT_TRUE(p);
    EXPECT_TRUE(q);
    EXPECT_TRUE(r);

    p_ = p; q_ = q; r_ = r;
    ++count_;
  }

  MsgConstPtr p_{nullptr}, q_{nullptr}, r_{nullptr};
  uint16_t count_{0U};
};

typedef message_filters::sync_policies::LatestTime<Msg, Msg, Msg> Policy3;
typedef message_filters::Synchronizer<Policy3> Sync3;

class LatestTimePolicy : public ::testing::Test
{
protected:
  rclcpp::Node::SharedPtr node;
  rclcpp::SyncParametersClient::SharedPtr param_client;
  std::unique_ptr<Sync3> sync;
  Helper h;
  std::vector<MsgPtr> p;
  std::vector<MsgPtr> q;
  std::vector<MsgPtr> r;

  // Simulated time, so that the rates the policy measures are exact and the tests do not
  // depend on how precisely the test process is scheduled.
  rclcpp::Clock::SharedPtr clock;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_publisher;
  std::unique_ptr<rclcpp::TimeSource> time_source;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor;

  virtual void SetUp()
  {
    // Shutdown in case there was a dangling global context from other test fixtures
    rclcpp::shutdown();
    rclcpp::init(0, nullptr);
    node = std::make_shared<rclcpp::Node>("clock_sleep_node");
    param_client = std::make_shared<rclcpp::SyncParametersClient>(node);
    ASSERT_TRUE(param_client->wait_for_service(std::chrono::seconds(5)));

    p.reserve(12U);
    q.reserve(6U);
    r.reserve(3U);
    for (std::size_t idx = 0U; idx < 12U; ++idx) {
      MsgPtr p_idx(std::make_shared<Msg>()); p_idx->data = idx; p.push_back(p_idx);
      if (idx % 2U == 0U) {
        MsgPtr q_idx(std::make_shared<Msg>()); q_idx->data = idx; q.push_back(q_idx);
      }
      if (idx % 4U == 0U) {
        MsgPtr r_idx(std::make_shared<Msg>()); r_idx->data = idx; r.push_back(r_idx);
      }
    }
  }

  void TearDown()
  {
    sync.reset();
    executor.reset();
    time_source.reset();
    clock_publisher.reset();
    clock.reset();
    node.reset();
    rclcpp::shutdown();
  }

  void useSimTime()
  {
    param_client->set_parameters({rclcpp::Parameter("use_sim_time", true)});
    clock = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
    clock_publisher = node->create_publisher<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::ClockQoS());
    time_source = std::make_unique<rclcpp::TimeSource>();
    time_source->attachNode(node);
    time_source->attachClock(clock);
    sync = std::make_unique<Sync3>(Policy3(clock));
    sync->registerCallback(
      std::bind(
        &Helper::cb, &h, std::placeholders::_1,
        std::placeholders::_2,
        std::placeholders::_3));
    executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>();
    executor->add_node(node);
  }

  // Advance simulated time by 20ms, i.e. one period at 50Hz.
  void advanceSimTime()
  {
    auto new_time = clock->now() + rclcpp::Duration(std::chrono::milliseconds(20));
    auto msg = rosgraph_msgs::msg::Clock();
    msg.clock = rclcpp::Time(new_time);
    clock_publisher->publish(msg);
    while (rclcpp::ok() && clock->now() < new_time) {
      executor->spin_once(std::chrono::milliseconds(10));
    }
  }
};


TEST_F(LatestTimePolicy, Leading)
{
  useSimTime();
  for (std::size_t idx = 0U; idx < 8U; ++idx) {
    if (idx % 2U == 0U) {
      sync->add<1>(q[idx / 2U]);
    }
    if (idx % 4U == 0U) {
      sync->add<2>(r[idx / 4U]);
    }
    sync->add<0>(p[idx]);

    EXPECT_EQ(h.count_, idx);
    if (idx > 0) {
      EXPECT_EQ(h.p_->data, p[idx]->data);
      EXPECT_EQ(h.q_->data, q[idx / 2U]->data);
      EXPECT_EQ(h.r_->data, r[idx / 4U]->data);
    } else {
      EXPECT_FALSE(h.p_);
      EXPECT_FALSE(h.q_);
      EXPECT_FALSE(h.r_);
    }

    advanceSimTime();
  }
}

TEST_F(LatestTimePolicy, Trailing)
{
  useSimTime();
  for (std::size_t idx = 0U; idx < 8U; ++idx) {
    if (idx % 2U == 1U) {
      sync->add<1>(q[(idx - 1U) / 2U]);
    }
    if (idx % 4U == 3U) {
      sync->add<2>(r[(idx - 3U) / 4U]);
    }
    sync->add<0>(p[idx]);

    if (idx > 2U) {
      EXPECT_EQ(h.count_, idx - 2U);
      EXPECT_EQ(h.p_->data, p[idx]->data);
      EXPECT_EQ(h.q_->data, q[(idx - 1U) / 2U]->data);
      EXPECT_EQ(h.r_->data, r[(idx - 3U) / 4U]->data);
    } else {
      EXPECT_FALSE(h.p_);
      EXPECT_FALSE(h.q_);
      EXPECT_FALSE(h.r_);
    }

    advanceSimTime();
  }
}

TEST_F(LatestTimePolicy, ChangeRateLeading)
{
  useSimTime();

  std::size_t p_idx = 3U;
  for (std::size_t idx = 0U; idx < 12U; ++idx) {
    if (idx % 2U == 0U) {
      sync->add<1>(q[idx / 2U]);
    }

    if (idx % 4U == 0U) {
      sync->add<2>(r[idx / 4U]);
    }

    if (idx < 4U) {
      sync->add<0>(p[idx]);
    } else {  // Change rate of p
      if (idx % 3U == 0U) {
        sync->add<0>(p[++p_idx]);
      }
    }

    // operates like "Leading" test for idx <= 3
    if (idx >= 1U && idx < 4U) {
      EXPECT_EQ(h.count_, idx);
      EXPECT_EQ(h.p_->data, p[idx]->data);
      EXPECT_EQ(h.q_->data, q[idx / 2U]->data);
      EXPECT_EQ(h.r_->data, r[idx / 4U]->data);
    } else if (idx >= 4U && idx < 6U) {
      // p rate is changed but isn't detected as late until idx==6,
      // since q is 500Hz and p isn't late yet when q checks at idx==4.
      // Will not publish again until idx==6 when q is found as new pivot.
      // Same behavior as initialization dropping faster messages until rates of all are known
      // or found to be late.
      EXPECT_EQ(h.count_, (idx + 2U) / 2U);
      EXPECT_EQ(h.p_->data, p[3]->data);
      EXPECT_EQ(h.q_->data, q[1]->data);
      EXPECT_EQ(h.r_->data, r[0]->data);
    } else if (idx >= 6U) {
      // New actual rate of p computed when is received after q when idx==6
      // for idx >= 6, follows normal "Leading" pattern again
      // with pivot on q
      EXPECT_EQ(h.count_, (idx + 2U) / 2U);
      EXPECT_EQ(h.p_->data, p[idx / 2U]->data);
      EXPECT_EQ(h.q_->data, q[idx / 2U]->data);
      EXPECT_EQ(h.r_->data, r[(idx - 2U) / 4U]->data);
    } else {
      EXPECT_FALSE(h.p_);
      EXPECT_FALSE(h.q_);
      EXPECT_FALSE(h.r_);
    }

    advanceSimTime();
  }
}

TEST_F(LatestTimePolicy, ChangeRateTrailing)
{
  useSimTime();

  std::size_t p_idx = 3U;
  for (std::size_t idx = 0U; idx < 12U; ++idx) {
    if (idx % 2U == 1U) {
      sync->add<1>(q[(idx - 1U) / 2U]);
    }

    if (idx % 4U == 3U) {
      sync->add<2>(r[(idx - 3U) / 4U]);
    }

    if (idx < 4U) {
      sync->add<0>(p[idx]);
    } else {  // Change rate of p (still 1kHz @ idx == 4)
      if (idx % 3U == 1U) {
        sync->add<0>(p[++p_idx]);
      }
    }

    // operates like "Trailing" test for idx <= 3
    if (idx > 2U && idx <= 4U) {
      EXPECT_EQ(h.count_, idx - 2U);
      EXPECT_EQ(h.p_->data, p[idx]->data);
      EXPECT_EQ(h.q_->data, q[(idx - 1U) / 2U]->data);
      EXPECT_EQ(h.r_->data, r[(idx - 3U) / 4U]->data);
    } else if (idx > 4U && idx < 7U) {
      // Rate of p still 1kHz @ idx==4.
      // Then, change rate of p lower than q when idx==5.
      // At idx==5, policy still doesn't know that p is late when q is received.
      // Same behavior as initialization dropping faster messages until rates of all are known
      // or found to be late.
      EXPECT_EQ(h.count_, 2U);
      EXPECT_EQ(h.p_->data, p[4U]->data);
      EXPECT_EQ(h.q_->data, q[1U]->data);
      EXPECT_EQ(h.r_->data, r[0U]->data);
    } else if (idx >= 7U) {
      // Will not publish again until idx==7, since rate of q is 500Hz
      // and p is calculated as late when q recieved when idx==7 -- this makes q new pivot.
      // Since q is new pivot and publishes when idx==7,
      // and r comes in after q, r is now trailing.
      // New actual rate of p computed when is received after q when idx==7
      // for idx >= 7, follows normal "Trailing" pattern again
      // with pivot on q
      EXPECT_EQ(h.count_, (idx - 1U) / 2U);
      EXPECT_EQ(h.p_->data, p[(idx + 1U) / 2U]->data);
      EXPECT_EQ(h.q_->data, q[(idx - 1U) / 2U]->data);
      EXPECT_EQ(h.r_->data, r[(idx - 5U) / 4U]->data);
    } else {
      EXPECT_FALSE(h.p_);
      EXPECT_FALSE(h.q_);
      EXPECT_FALSE(h.r_);
    }

    advanceSimTime();
  }
}

TEST_F(LatestTimePolicy, SlowestStartsFirst)
{
  // The slowest topic (r) delivers two messages before the others deliver any,
  // and the topics start in the reverse of their channel order.
  useSimTime();

  MsgPtr last_p, last_q, last_r;
  for (std::size_t tick = 0U; tick < 14U; ++tick) {
    if (tick % 4U == 0U) {
      last_r = std::make_shared<Msg>(); last_r->data = tick;
      sync->add<2>(last_r);
    }
    if (tick >= 5U && tick % 2U == 1U) {
      last_q = std::make_shared<Msg>(); last_q->data = tick;
      sync->add<1>(last_q);
    }
    if (tick >= 7U) {
      last_p = std::make_shared<Msg>(); last_p->data = tick;
      sync->add<0>(last_p);
    }

    if (tick >= 8U) {
      // p is the fastest topic and publishes once its rate is known
      EXPECT_EQ(h.count_, tick - 7U);
      EXPECT_EQ(h.p_->data, last_p->data);
      EXPECT_EQ(h.q_->data, last_q->data);
      EXPECT_EQ(h.r_->data, last_r->data);
    } else {
      EXPECT_EQ(h.count_, 0U);
    }

    advanceSimTime();
  }
}

TEST(LatestTimePolicyClock, NullClockConstruction)
{
  // Constructing with a null clock must not dereference it.
  Policy3 policy{rclcpp::Clock::SharedPtr{}};
  const Policy3::RateConfig config{0.9, 0.3, 10.0};
  Policy3 shared_policy{rclcpp::Clock::SharedPtr{}, config};
  Policy3 per_message_policy{rclcpp::Clock::SharedPtr{}, config, config, config};
}

TEST_F(LatestTimePolicy, RateConfigConstructors)
{
  useSimTime();

  const Policy3::RateConfig config{0.9, 0.3, 10.0};
  Sync3 shared_sync(Policy3(clock, config));
  Sync3 per_message_sync(Policy3(clock, config, config, config));
  Helper shared_h;
  Helper per_message_h;
  shared_sync.registerCallback(
    std::bind(
      &Helper::cb, &shared_h, std::placeholders::_1,
      std::placeholders::_2,
      std::placeholders::_3));
  per_message_sync.registerCallback(
    std::bind(
      &Helper::cb, &per_message_h, std::placeholders::_1,
      std::placeholders::_2,
      std::placeholders::_3));

  // Same pattern as the "Leading" test
  for (std::size_t idx = 0U; idx < 8U; ++idx) {
    if (idx % 2U == 0U) {
      shared_sync.add<1>(q[idx / 2U]);
      per_message_sync.add<1>(q[idx / 2U]);
    }
    if (idx % 4U == 0U) {
      shared_sync.add<2>(r[idx / 4U]);
      per_message_sync.add<2>(r[idx / 4U]);
    }
    shared_sync.add<0>(p[idx]);
    per_message_sync.add<0>(p[idx]);

    EXPECT_EQ(shared_h.count_, idx);
    EXPECT_EQ(per_message_h.count_, idx);

    advanceSimTime();
  }
}

TEST_F(LatestTimePolicy, RateConfigPerMessageType)
{
  // Checks that each message type gets its own RateConfig.
  //
  // With perfectly regular periods the configs have no effect: the rate settles at exactly
  // 1 / period whatever rate_ema_alpha is, and the error estimate stays at 0. So p and q both
  // start with one 2-tick period (25 Hz) followed by 1-tick periods (50 Hz), and get different
  // rate_ema_alpha values. After their second period the estimated rate is
  //   rate_ema_alpha * 50 Hz + (1 - rate_ema_alpha) * 25 Hz
  // i.e. 47.5 Hz for q (alpha 0.9) but only 27.5 Hz for p (alpha 0.1), and q stays ahead of p
  // from then on. The fastest message type is the pivot, so from tick 4 the callback fires when
  // q arrives, after p, and carries both of this tick's messages. Had p been given q's config,
  // p would be the pivot and the callback would carry the previous tick's q.
  //
  // Tick-by-tick (r is added first in a tick, then p, then q):
  //   tick 0: q, then r, initialize. No callback.
  //   tick 1: p initializes. No callback.
  //   tick 2: q measures 25 Hz and is the only message type with a rate: callback (p1, q2, r0).
  //   tick 3: p measures 25 Hz, tying with q; the tie goes to the lower index, so p is the pivot:
  //           callback (p3, q2, r0). Then q rises to 47.5 Hz and is the pivot: callback
  //           (p3, q3, r0).
  //   tick 4: r measures 12.5 Hz, p rises to 27.5 Hz, q (still the fastest) rises to 49.75 Hz:
  //           one callback, on q, (p4, q4, r4).
  //   tick 5 onwards: as tick 4, one callback per tick, on q.
  //
  // The error estimates start at |25 Hz - 50 Hz| = 25 Hz, so the step-change and lateness
  // thresholds start at 10 * 25 Hz = 250 Hz. The deviation from 50 Hz is at most 25 Hz and only
  // shrinks, while each error estimate stays above 0.3 times it, so neither check ever fires.
  //
  // q starts before r, and r before p, so filling the rates in arrival order (issue #110) would
  // give p's slot q's config.
  useSimTime();

  const Policy3::RateConfig p_config{0.1, 0.3, 10.0};
  const Policy3::RateConfig q_config{0.9, 0.3, 10.0};
  const Policy3::RateConfig r_config{0.5, 0.3, 10.0};
  Sync3 config_sync(Policy3(clock, p_config, q_config, r_config));
  Helper config_h;
  config_sync.registerCallback(
    std::bind(
      &Helper::cb, &config_h, std::placeholders::_1,
      std::placeholders::_2,
      std::placeholders::_3));

  auto make_msg = [](std::size_t data) {
      MsgPtr msg = std::make_shared<Msg>();
      msg->data = data;
      return msg;
    };

  MsgPtr last_r;
  for (std::size_t tick = 0U; tick < 12U; ++tick) {
    if (tick == 0U) {
      config_sync.add<1>(make_msg(tick));
      last_r = make_msg(tick);
      config_sync.add<2>(last_r);
    } else {
      if (tick % 4U == 0U) {
        last_r = make_msg(tick);
        config_sync.add<2>(last_r);
      }
      if (tick != 2U) {
        config_sync.add<0>(make_msg(tick));
      }
      if (tick != 1U) {
        config_sync.add<1>(make_msg(tick));
      }
    }

    if (tick < 2U) {
      EXPECT_EQ(config_h.count_, 0U);
    } else if (tick == 2U) {
      EXPECT_EQ(config_h.count_, 1U);
      EXPECT_EQ(config_h.p_->data, 1U);
      EXPECT_EQ(config_h.q_->data, 2U);
      EXPECT_EQ(config_h.r_->data, 0U);
    } else {
      EXPECT_EQ(config_h.count_, tick) << "tick " << tick;
      EXPECT_EQ(config_h.p_->data, tick) << "tick " << tick;
      EXPECT_EQ(config_h.q_->data, tick) << "tick " << tick;
      EXPECT_EQ(config_h.r_->data, last_r->data) << "tick " << tick;
    }

    advanceSimTime();
  }
}
}  // namespace

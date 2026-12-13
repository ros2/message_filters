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

#ifndef MESSAGE_FILTERS__CACHE_HPP_
#define MESSAGE_FILTERS__CACHE_HPP_

#include <algorithm>
#include <cstddef>
#include <deque>
#include <functional>
#include <iterator>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <type_traits>
#include <vector>

#include <rclcpp/logging.hpp>
#include <rclcpp/time.hpp>

#include "message_filters/connection.hpp"
#include "message_filters/simple_filter.hpp"
#include "message_filters/message_traits.hpp"

namespace message_filters
{
/**
 * \brief Stores a time history of messages
 *
 * Keeps the N most recent messages by timestamp, not arrival order.
 * An older timestamp alone does not indicate a clock reset. Call clear() when
 * starting a new time epoch, for example after seeking backwards in a bag.
 *
 * Cache immediately passes messages through to its output connections.
 *
 * \section cache_connections CONNECTIONS
 *
 * Cache's input and output connections are both of the same signature as rclcpp subscription callbacks, ie.
\verbatim
void callback(const std::shared_ptr<M const> &);
\endverbatim
 */
template<class M,
  template<typename> typename TimeGetter = message_traits::DefaultTimeGetter>
requires message_traits::TimeGetterFor<TimeGetter, M>
class Cache : public SimpleFilter<M>
{
public:
  using MConstPtr = std::shared_ptr<M const>;
  using EventType = MessageEvent<M const>;

  // A custom TimeGetter extracts the timestamp itself, so the headerless
  // fallback only applies when the default getter has no header to read.
  static constexpr bool kMessageProvidesTime =
    message_traits::HasHeader<M>::value ||
    !std::is_same_v<TimeGetter<M>, message_traits::DefaultTimeGetter<M>>;

  template<class F>
  explicit Cache(F & f, unsigned int cache_size = 1)
  : Cache(f, cache_size, false) {}

  template<class F>
  explicit Cache(F & f, unsigned int cache_size, bool allow_headerless)
  {
    setCacheSize(cache_size);
    connectInput(f);

    if (kMessageProvidesTime) {
      getMessageTime = getMessageTimeFromHeader;
    } else if (allow_headerless) {
      getMessageTime = getMessageReceiveTime;
    } else {
      throw std::runtime_error("Caching messages with no header not allowed");
    }
  }

  /**
   * Initializes a Message Cache without specifying a parent filter. This implies that in
   * order to populate the cache, the user then has to call add themselves, or connectInput() is
   * called later
   */
  explicit Cache(unsigned int cache_size = 1)
  : Cache(cache_size, false) {}

  /**
   * Initializes a Message Cache without specifying a parent filter. This implies that in
   * order to populate the cache, the user then has to call add themselves, or connectInput() is
   * called later
   */
  explicit Cache(unsigned int cache_size, bool allow_headerless)
  {
    setCacheSize(cache_size);

    if (kMessageProvidesTime) {
      getMessageTime = getMessageTimeFromHeader;
    } else if (allow_headerless) {
      getMessageTime = getMessageReceiveTime;
    } else {
      throw std::runtime_error("Caching messages with no header not allowed");
    }
  }

  template<class F>
  void connectInput(F & f)
  {
    incoming_connection_ = f.registerCallback(
      typename SimpleFilter<M>::EventCallback(
        [this](const EventType & evt) {callback(evt);}));
  }

  ~Cache()
  {
    incoming_connection_.disconnect();
  }

  /**
   * Set the size of the cache.
   * \param cache_size The new size the cache should be. Must be > 0
   */
  void setCacheSize(unsigned int cache_size)
  {
    if (cache_size == 0) {
      RCLCPP_ERROR(rclcpp::get_logger("message_filters"), "Cannot set cache size to 0");
      return;
    }

    cache_size_ = cache_size;
  }

  /// Discard stored messages without disconnecting the input or output callbacks.
  void clear()
  {
    std::lock_guard<std::mutex> lock(cache_lock_);
    cache_.clear();
  }

  /**
   * \brief Add a message to the cache, and pop off any elements that are too old.
   * This method is registered with a data provider when connectTo is called.
   */
  void add(const MConstPtr & msg)
  {
    add(EventType(msg));
  }

  /**
   * \brief Add a message to the cache, and pop off any elements that are too old.
   * This method is registered with a data provider when connectTo is called.
   */
  void add(const EventType & evt)
  {
    {
      std::lock_guard<std::mutex> lock(cache_lock_);

      const rclcpp::Time evt_stamp = getMessageTime(evt);
      // A late arrival outside the retained window must not evict a newer sample.
      // Still forward the event to downstream callbacks after releasing the lock.
      while (cache_.size() > cache_size_) {
        cache_.pop_front();
      }
      if (cache_.size() < cache_size_ || evt_stamp >= getMessageTime(cache_.front())) {
        if (cache_.size() == cache_size_) {
          cache_.pop_front();
        }
        auto it = std::lower_bound(
          cache_.begin(), cache_.end(), evt_stamp,
          [this](const EventType & e, const rclcpp::Time & t) {
            return getMessageTime(e) < t;
          });
        cache_.insert(it, evt);
      }
    }

    this->signalMessage(evt);
  }

  /**
   * \brief Receive a vector of messages that occur between a start and end time (inclusive).
   *
   * This call is non-blocking, and only aggregates messages it has already received.
   * It will not wait for messages have not yet been received, but occur in the interval.
   * \param start The start of the requested interval
   * \param end The end of the requested interval
   */
  [[nodiscard]] std::vector<MConstPtr> getInterval(
    const rclcpp::Time & start, const rclcpp::Time & end) const
  {
    std::lock_guard<std::mutex> lock(cache_lock_);

    // Binary search for the first element >= start
    auto start_it = std::lower_bound(
      cache_.begin(), cache_.end(), start,
      [this](const EventType & e, const rclcpp::Time & t) {
        return getMessageTime(e) < t;
      });

    // Binary search for the first element > end
    auto end_it = std::upper_bound(
      start_it, cache_.end(), end,
      [this](const rclcpp::Time & t, const EventType & e) {
        return t < getMessageTime(e);
      });

    std::vector<MConstPtr> interval_elems;
    interval_elems.reserve(static_cast<size_t>(std::distance(start_it, end_it)));
    for (auto it = start_it; it != end_it; ++it) {
      interval_elems.push_back(it->getMessage());
    }

    return interval_elems;
  }


  /**
   * \brief Retrieve the smallest interval of messages that surrounds an interval from start to end.
   *
   * If the messages in the cache do not surround (start,end), then this will return the interval
   * that gets closest to surrounding (start,end)
   */
  [[nodiscard]] std::vector<MConstPtr> getSurroundingInterval(
    const rclcpp::Time & start, const rclcpp::Time & end) const
  {
    std::lock_guard<std::mutex> lock(cache_lock_);
    if (cache_.empty()) {
      return {};
    }

    // Find the last element whose time <= start (i.e. one before lower_bound(start))
    auto start_it = std::lower_bound(
      cache_.begin(), cache_.end(), start,
      [this](const EventType & e, const rclcpp::Time & t) {
        return getMessageTime(e) < t;
      });
    if (start_it != cache_.begin()) {
      --start_it;
    }

    // Find the first element whose time >= end (i.e. lower_bound(end))
    auto end_it = std::lower_bound(
      start_it, cache_.end(), end,
      [this](const EventType & e, const rclcpp::Time & t) {
        return getMessageTime(e) < t;
      });
    if (end_it != cache_.end()) {
      ++end_it;  // include the element at/after end
    }

    std::vector<MConstPtr> interval_elems;
    interval_elems.reserve(static_cast<size_t>(std::distance(start_it, end_it)));
    for (auto it = start_it; it != end_it; ++it) {
      interval_elems.push_back(it->getMessage());
    }

    return interval_elems;
  }

  /**
   * \brief Grab the newest element that occurs right before the specified time.
   * \param time Time that must occur right after the returned elem
   * \returns shared_ptr to the newest elem that occurs before 'time'. NULL if doesn't exist
   */
  [[nodiscard]] MConstPtr getElemBeforeTime(const rclcpp::Time & time) const
  {
    std::lock_guard<std::mutex> lock(cache_lock_);

    // lower_bound finds the first element >= time; the element before it is < time
    auto it = std::lower_bound(
      cache_.begin(), cache_.end(), time,
      [this](const EventType & e, const rclcpp::Time & t) {
        return getMessageTime(e) < t;
      });

    if (it == cache_.begin()) {
      return {};
    }
    --it;
    return it->getMessage();
  }

  /**
   * \brief Grab the oldest element that occurs right after the specified time.
   * \param time Time that must occur right before the returned elem
   * \returns shared_ptr to the oldest elem that occurs after 'time'. NULL if doesn't exist
   */
  [[nodiscard]] MConstPtr getElemAfterTime(const rclcpp::Time & time) const
  {
    std::lock_guard<std::mutex> lock(cache_lock_);

    // upper_bound finds the first element strictly > time
    auto it = std::upper_bound(
      cache_.begin(), cache_.end(), time,
      [this](const rclcpp::Time & t, const EventType & e) {
        return t < getMessageTime(e);
      });

    if (it == cache_.end()) {
      return {};
    }
    return it->getMessage();
  }

  /**
   * \brief Returns the timestamp associated with the newest packet cache
   */
  [[nodiscard]] rclcpp::Time getLatestTime() const
  {
    namespace mt = message_filters::message_traits;

    std::lock_guard<std::mutex> lock(cache_lock_);

    rclcpp::Time latest_time;

    if (!cache_.empty()) {
      latest_time = getMessageTime(cache_.back());
    }

    return latest_time;
  }

  /**
   * \brief Returns the timestamp associated with the oldest packet cache
   */
  [[nodiscard]] rclcpp::Time getOldestTime() const
  {
    namespace mt = message_filters::message_traits;

    std::lock_guard<std::mutex> lock(cache_lock_);

    rclcpp::Time oldest_time;

    if (!cache_.empty()) {
      oldest_time = getMessageTime(cache_.front());
    }

    return oldest_time;
  }

private:
  void callback(const EventType & evt)
  {
    add(evt);
  }

  static rclcpp::Time getMessageTimeFromHeader(const EventType & evt)
  {
    return TimeGetter<M>::getTime(*(evt.getMessage()));
  }

  static rclcpp::Time getMessageReceiveTime(const EventType & evt)
  {
    return evt.getReceiptTime();
  }

  mutable std::mutex cache_lock_;      //!< Lock for cache_
  std::deque<EventType> cache_;        //!< Cache for the messages
  unsigned int cache_size_ = 1;        //!< Maximum number of elements allowed in the cache.

  Connection incoming_connection_;

  std::function<rclcpp::Time(const EventType & evt)> getMessageTime;
};
}  // namespace message_filters

#endif  // MESSAGE_FILTERS__CACHE_HPP_

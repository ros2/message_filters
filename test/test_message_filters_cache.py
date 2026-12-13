# Copyright 2015, Open Source Robotics Foundation, Inc. All rights reserved.
# Copyright 2015, Martin Llofriu. All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the Willow Garage nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

# import time
import unittest

import pytest
import rclpy

from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.time import Time
from std_msgs.msg import String

# noqa is for importing local modules after modules from another package
from message_filters import Cache, Subscriber   # noqa: I100

PKG = 'message_filters'


class AnonymMsg:
    class AnonymHeader:

        def __init__(self):
            self.stamp = Time()

    def __init__(self):
        self.header = AnonymMsg.AnonymHeader()


class TestCache(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('my_node', namespace='/my_ns')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_all_funcs(self):
        sub = Subscriber(self.node, String, '/empty')
        cache = Cache(sub, 5)

        msg = AnonymMsg()
        msg.header.stamp = Time(seconds=0)
        cache.add(msg)

        msg = AnonymMsg()
        msg.header.stamp = Time(seconds=1)
        cache.add(msg)

        msg = AnonymMsg()
        msg.header.stamp = Time(seconds=2)
        cache.add(msg)

        msg = AnonymMsg()
        msg.header.stamp = Time(seconds=3)
        cache.add(msg)

        msg = AnonymMsg()
        msg.header.stamp = Time(seconds=4)
        cache.add(msg)

        length = len(cache.getInterval(Time(seconds=2.5),
                                       Time(seconds=3.5)))
        self.assertEqual(length, 1, 'invalid number of messages' +
                                    ' returned in getInterval 1')

        length = len(cache.getInterval(Time(seconds=2),
                                       Time(seconds=3)))
        self.assertEqual(length, 2, 'invalid number of messages' +
                                    ' returned in getInterval 2')

        length = len(cache.getInterval(Time(),
                                       Time(seconds=4)))
        self.assertEqual(length, 5, 'invalid number of messages' +
                                    ' returned in getInterval 5')

        s = cache.getElemAfterTime(Time()).header.stamp
        self.assertEqual(s, Time(), 'invalid msg return by getElemAfterTime')

        s = cache.getElemBeforeTime(Time(seconds=3.5)).header.stamp
        self.assertEqual(s, Time(seconds=3),
                         'invalid msg return by getElemBeforeTime')

        s = cache.getLatestTime()
        self.assertEqual(s, Time(seconds=4),
                         'invalid stamp return by getLatestTime')

        s = cache.getOldestTime()
        self.assertEqual(s, Time(),
                         'invalid stamp return by getOldestTime')

        # Add another msg to fill the buffer
        msg = AnonymMsg()
        msg.header.stamp = Time(seconds=5)
        cache.add(msg)

        # Test that it discarded the right one
        s = cache.getOldestTime()
        self.assertEqual(s, Time(seconds=1), 'wrong message discarded')

    def test_out_of_order(self):
        sub = Subscriber(self.node, String, '/empty')
        cache = Cache(sub, 3)

        for seconds in (2, 0, 3, 1):
            msg = AnonymMsg()
            msg.header.stamp = Time(seconds=seconds)
            cache.add(msg)

        # The cache is kept sorted by stamp, and the oldest stamp is discarded
        self.assertEqual(
            cache.cache_times,
            [Time(seconds=1), Time(seconds=2), Time(seconds=3)])
        self.assertEqual(
            [m.header.stamp for m in cache.cache_msgs],
            [Time(seconds=1), Time(seconds=2), Time(seconds=3)])
        self.assertEqual(cache.getOldestTime(), Time(seconds=1))
        self.assertEqual(cache.getLatestTime(), Time(seconds=3))
        self.assertEqual(cache.getLast().header.stamp, Time(seconds=3))
        self.assertEqual(
            cache.getElemBeforeTime(Time(seconds=2.5)).header.stamp,
            Time(seconds=2))
        self.assertEqual(
            cache.getElemAfterTime(Time(seconds=1.5)).header.stamp,
            Time(seconds=2))

    def test_lookup_boundaries(self):
        cache = Cache(Subscriber(self.node, String, '/empty'), 4)
        stamp = Time(seconds=2)
        self.assertIsNone(cache.getElemBeforeTime(stamp))
        self.assertIsNone(cache.getElemAfterTime(stamp))
        self.assertEqual(cache.getInterval(stamp, stamp), [])

        first, later, earlier, second = [AnonymMsg() for _ in range(4)]
        for msg, seconds in [(first, 2), (later, 3), (earlier, 1), (second, 2)]:
            msg.header.stamp = Time(seconds=seconds)
            cache.add(msg)

        # Equal stamps preserve arrival order, including at both interval ends.
        self.assertIs(cache.getElemAfterTime(stamp), first)
        self.assertIs(cache.getElemBeforeTime(stamp), second)
        self.assertEqual(cache.getInterval(stamp, stamp), [first, second])
        self.assertIsNone(cache.getElemBeforeTime(Time()))
        self.assertIsNone(cache.getElemAfterTime(Time(seconds=4)))

    def test_headerless(self):
        sub = Subscriber(self.node, String, '/empty')
        cache = Cache(sub, 5, allow_headerless=False)

        msg = String()
        with pytest.raises(
            RuntimeError,
            match='Can not use message filters messages '
                  'without timestamp information when '
                  '"allow_headerless" is disabled. '
                  'Auto assign ROSTIME to headerless '
                  'messages once enabling constructor '
                  'option of "allow_headerless"',
        ):
            cache.add(msg)

        cache = Cache(sub, 5, allow_headerless=True)
        cache.add(msg)

        s = cache.getElemAfterTime(Time(clock_type=ClockType.ROS_TIME))
        self.assertEqual(s, msg,
                         'invalid msg returned in headerless scenario')

        currentRosTime = Clock(clock_type=ClockType.ROS_TIME).now()
        s = cache.getElemAfterTime(currentRosTime)
        self.assertIsNone(s, 'invalid msg returned in headerless scenario')

        cache.add(msg)

        s = cache.getInterval(Time(clock_type=ClockType.ROS_TIME),
                              currentRosTime)
        self.assertEqual(s, [msg],
                         'invalid msg returned in headerless scenario')

        s = cache.getInterval(Time(clock_type=ClockType.ROS_TIME),
                              (currentRosTime + Duration(seconds=2)))
        self.assertEqual(s, [msg, msg],
                         'invalid msg returned in headerless scenario')


if __name__ == '__main__':
    suite = unittest.TestSuite()
    suite.addTest(TestCache('test_all_funcs'))
    suite.addTest(TestCache('test_headerless'))
    unittest.TextTestRunner(verbosity=2).run(suite)

# Copyright 2009, Willow Garage, Inc. All rights reserved.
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

import random
import unittest

import message_filters
from message_filters import ApproximateTimeSynchronizer

from rclpy.clock import Clock
from rclpy.clock_type import ClockType
from rclpy.duration import Duration
from rclpy.time import Time


class MockHeader:
    pass


class MockMessage:

    def __init__(self, stamp, data):
        self.header = MockHeader()
        self.header.stamp = stamp
        self.data = data


class MockHeaderlessMessage:

    def __init__(self, data):
        self.data = data


class MockFilter(message_filters.SimpleFilter):
    pass


class TestApproxSync(unittest.TestCase):

    def cb_collector_2msg(self, msg1, msg2):
        self.collector.append((msg1, msg2))

    def test_approx(self):
        # Simple case, pairs of messages,
        # make sure that they get combined
        m0 = MockFilter()
        m1 = MockFilter()
        ts = ApproximateTimeSynchronizer([m0, m1], 1, 0.1)
        ts.registerCallback(self.cb_collector_2msg)

        for t in range(10):
            self.collector = []
            msg0 = MockMessage(Time(seconds=t), 33)
            msg1 = MockMessage(Time(seconds=t), 34)
            m0.signalMessage(msg0)
            self.assertEqual(self.collector, [])
            m1.signalMessage(msg1)
            self.assertEqual(self.collector, [(msg0, msg1)])

        # Scramble sequences of length N.
        # Make sure that TimeSequencer recombines them.
        random.seed(0)
        for N in range(1, 10):
            m0 = MockFilter()
            m1 = MockFilter()
            seq0 = [MockMessage(Time(seconds=t), random.random())
                    for t in range(N)]
            seq1 = [MockMessage(Time(seconds=t), random.random())
                    for t in range(N)]
            # random.shuffle(seq0)
            ts = ApproximateTimeSynchronizer([m0, m1], N, 0.1)
            ts.registerCallback(self.cb_collector_2msg)
            self.collector = []
            for msg in random.sample(seq0, N):
                m0.signalMessage(msg)
            self.assertEqual(self.collector, [])
            for msg in random.sample(seq1, N):
                m1.signalMessage(msg)
            self.assertEqual(set(self.collector), set(zip(seq0, seq1)))

        # test headerless scenarios: scramble sequences of length N of
        # headerless and header-having messages.
        clock = Clock(clock_type=ClockType.ROS_TIME)
        random.seed(0)
        for N in range(1, 10):
            m0 = MockFilter()
            m1 = MockFilter()
            seq0 = [MockMessage((clock.now() + Duration(seconds=t)),
                    random.random()) for t in range(N)]
            seq1 = [MockHeaderlessMessage(random.random()) for t in range(N)]

            ts = ApproximateTimeSynchronizer([m0, m1], N, 10,
                                             allow_headerless=True)
            ts.registerCallback(self.cb_collector_2msg)
            self.collector = []
            for msg in random.sample(seq0, N):
                m0.signalMessage(msg)
            self.assertEqual(self.collector, [])

            for i in range(N):
                msg = seq1[i]
                m1.signalMessage(msg)
            self.assertEqual(set(self.collector), set(zip(seq0, seq1)))

    def test_approx_offset(self):
        # Same test than test_approx, but with an offset of 500 ms, 0.5*1e9 ns
        # Simple case, pairs of messages,
        # make sure that they get combined
        m0 = MockFilter()
        m1 = MockFilter()
        ts = ApproximateTimeSynchronizer([m0, m1], 1, 0.1, queue_offset=[int(0.5*1e9), 0])
        ts.registerCallback(self.cb_collector_2msg)

        for t in range(10):
            self.collector = []
            msg0 = MockMessage(Time(seconds=t+0.5), 33)
            msg1 = MockMessage(Time(seconds=t), 34)
            m0.signalMessage(msg0)
            self.assertEqual(self.collector, [])
            m1.signalMessage(msg1)
            self.assertEqual(self.collector, [(msg0, msg1)])

        # Scramble sequences of length N.
        # Make sure that TimeSequencer recombines them.
        random.seed(0)
        for N in range(1, 10):
            m0 = MockFilter()
            m1 = MockFilter()
            seq0 = [MockMessage(Time(seconds=t+0.5), random.random())
                    for t in range(N)]
            seq1 = [MockMessage(Time(seconds=t), random.random())
                    for t in range(N)]
            # random.shuffle(seq0)
            ts = ApproximateTimeSynchronizer([m0, m1], N, 0.1, queue_offset=[int(0.5*1e9), 0])
            ts.registerCallback(self.cb_collector_2msg)
            self.collector = []
            for msg in random.sample(seq0, N):
                m0.signalMessage(msg)
            self.assertEqual(self.collector, [])
            for msg in random.sample(seq1, N):
                m1.signalMessage(msg)
            self.assertEqual(set(self.collector), set(zip(seq0, seq1)))

        # test headerless scenarios: scramble sequences of length N of
        # headerless and header-having messages.
        clock = Clock(clock_type=ClockType.ROS_TIME)
        random.seed(0)
        for N in range(1, 10):
            m0 = MockFilter()
            m1 = MockFilter()
            seq0 = [MockMessage((clock.now() + Duration(seconds=t+0.5)),
                    random.random()) for t in range(N)]
            seq1 = [MockHeaderlessMessage(random.random()) for t in range(N)]

            ts = ApproximateTimeSynchronizer([m0, m1], N, 10,
                                             queue_offset=[int(0.5*1e9), 0],
                                             allow_headerless=True)
            ts.registerCallback(self.cb_collector_2msg)
            self.collector = []
            for msg in random.sample(seq0, N):
                m0.signalMessage(msg)
            self.assertEqual(self.collector, [])

            for i in range(N):
                msg = seq1[i]
                m1.signalMessage(msg)
            self.assertEqual(set(self.collector), set(zip(seq0, seq1)))

    def test_approx_offset_message_arrives_last(self):
        # Same pairs as test_approx_offset, but the message from the
        # offset input arrives after its partner
        m0 = MockFilter()
        m1 = MockFilter()
        ts = ApproximateTimeSynchronizer([m0, m1], 1, 0.1, queue_offset=[int(0.5*1e9), 0])
        ts.registerCallback(self.cb_collector_2msg)

        for t in range(10):
            self.collector = []
            msg0 = MockMessage(Time(seconds=t+0.5), 33)
            msg1 = MockMessage(Time(seconds=t), 34)
            m1.signalMessage(msg1)
            self.assertEqual(self.collector, [])
            m0.signalMessage(msg0)
            self.assertEqual(self.collector, [(msg0, msg1)])

        # Scrambled sequences of length N, delivered interleaved so either
        # input can complete a set
        random.seed(0)
        for N in range(1, 10):
            m0 = MockFilter()
            m1 = MockFilter()
            seq0 = [MockMessage(Time(seconds=t+0.5), random.random())
                    for t in range(N)]
            seq1 = [MockMessage(Time(seconds=t), random.random())
                    for t in range(N)]
            ts = ApproximateTimeSynchronizer([m0, m1], N, 0.1, queue_offset=[int(0.5*1e9), 0])
            ts.registerCallback(self.cb_collector_2msg)
            self.collector = []
            for msg in random.sample(seq1, N):
                m1.signalMessage(msg)
            self.assertEqual(self.collector, [])
            for msg in random.sample(seq0, N):
                m0.signalMessage(msg)
            self.assertEqual(set(self.collector), set(zip(seq0, seq1)))

    def test_approx_offset_stamp_below_offset(self):
        # A stamp smaller than its queue offset is stored under a negative
        # offset stamp. It must still synchronize in either arrival order
        # and must not leave the synchronizer lock held.
        for offset_input_first in (True, False):
            m0 = MockFilter()
            m1 = MockFilter()
            ts = ApproximateTimeSynchronizer([m0, m1], 10, 0.1, queue_offset=[int(0.5*1e9), 0])
            ts.registerCallback(self.cb_collector_2msg)
            self.collector = []
            msg0 = MockMessage(Time(seconds=0.45), 33)
            msg1 = MockMessage(Time(seconds=0), 34)
            if offset_input_first:
                m0.signalMessage(msg0)
                self.assertEqual(self.collector, [])
                m1.signalMessage(msg1)
            else:
                m1.signalMessage(msg1)
                self.assertEqual(self.collector, [])
                m0.signalMessage(msg0)
            self.assertEqual(self.collector, [(msg0, msg1)])
            self.assertFalse(ts.lock.locked())

    def test_approx_spread_equal_to_tolerance(self):
        # A set whose stamps are exactly tolerance_seconds apart is within the
        # tolerance, so it must be synchronized. A tolerance of 0 must still
        # synchronize identical stamps. A larger spread must not be.
        cases = [
            (0.0, Time(seconds=1), Time(seconds=1), True),
            (0.005, Time(seconds=1), Time(seconds=1, nanoseconds=5000000), True),
            (0.005, Time(seconds=1), Time(seconds=1, nanoseconds=6000000), False),
        ]
        for tolerance, stamp0, stamp1, synchronized in cases:
            for input0_first in (True, False):
                m0 = MockFilter()
                m1 = MockFilter()
                ts = ApproximateTimeSynchronizer([m0, m1], 10, tolerance)
                ts.registerCallback(self.cb_collector_2msg)
                self.collector = []
                msg0 = MockMessage(stamp0, 33)
                msg1 = MockMessage(stamp1, 34)
                if input0_first:
                    m0.signalMessage(msg0)
                    m1.signalMessage(msg1)
                else:
                    m1.signalMessage(msg1)
                    m0.signalMessage(msg0)
                expected = [(msg0, msg1)] if synchronized else []
                self.assertEqual(self.collector, expected,
                                 f'tolerance {tolerance}, stamps {stamp0} and {stamp1}')

    def test_lock_released_when_callback_raises(self):
        # An exception raised by a user callback must not leave the lock
        # held, otherwise every later add() would block forever.
        m0 = MockFilter()
        m1 = MockFilter()
        ts = ApproximateTimeSynchronizer([m0, m1], 10, 0.1)

        def raising_cb(msg0, msg1):
            raise RuntimeError('callback failure')

        conn = ts.registerCallback(raising_cb)
        m0.signalMessage(MockMessage(Time(seconds=1), 33))
        with self.assertRaises(RuntimeError):
            m1.signalMessage(MockMessage(Time(seconds=1), 34))
        self.assertFalse(ts.lock.locked())

        # The synchronizer keeps working afterwards
        ts.unregisterCallback(conn)
        ts.registerCallback(self.cb_collector_2msg)
        self.collector = []
        msg0 = MockMessage(Time(seconds=2), 33)
        msg1 = MockMessage(Time(seconds=2), 34)
        m0.signalMessage(msg0)
        m1.signalMessage(msg1)
        self.assertEqual(self.collector, [(msg0, msg1)])


if __name__ == '__main__':
    suite = unittest.TestSuite()
    suite.addTest(TestApproxSync('test_approx'))
    suite.addTest(TestApproxSync('test_approx_offset'))
    suite.addTest(TestApproxSync('test_approx_offset_message_arrives_last'))
    suite.addTest(TestApproxSync('test_approx_offset_stamp_below_offset'))
    suite.addTest(TestApproxSync('test_approx_spread_equal_to_tolerance'))
    suite.addTest(TestApproxSync('test_lock_released_when_callback_raises'))
    unittest.TextTestRunner(verbosity=2).run(suite)

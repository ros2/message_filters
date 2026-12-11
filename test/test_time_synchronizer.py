# Copyright 2010, Willow Garage, Inc. All rights reserved.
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

import functools
import unittest

from builtin_interfaces.msg import Time as TimeMsg
from message_filters import SimpleFilter, TimeSynchronizer


class MockHeader:
    pass


class MockMessage:

    def __init__(self, stamp, data):
        self.header = MockHeader()
        self.header.stamp = TimeMsg(sec=stamp)
        self.data = data


class MockFilter(SimpleFilter):
    pass


class TestDirected(unittest.TestCase):

    @staticmethod
    def collector_callback(msg1, msg2, collector):
        collector.append((msg1, msg2))

    def test_time_synchronizer_queue_lentgth(self):
        for N in range(1, 10):
            seq0 = [MockMessage(t, 0) for t in range(N)]
            seq1 = [MockMessage(t, 0) for t in range(N)]

            m0 = MockFilter()
            m1 = MockFilter()
            ts = TimeSynchronizer([m0, m1], N)

            collector = []
            ts.registerCallback(
                functools.partial(
                    self.collector_callback,
                    collector=collector,
                )
            )

            for msg in seq0:
                m0.signalMessage(msg)
            self.assertEqual(collector, [])
            for msg in seq1:
                m1.signalMessage(msg)
            self.assertEqual(set(collector), set(zip(seq0, seq1)))

    def test_time_synchronizer_drop_old_messages(self):
        collector = []

        filter_0 = MockFilter()
        filter_1 = MockFilter()
        ts = TimeSynchronizer([filter_0, filter_1], 10)
        ts.registerCallback(
            functools.partial(
                self.collector_callback,
                collector=collector,
            )
        )

        t1 = 0
        t2 = 1

        x0 = MockMessage(t1, 1)
        x1 = MockMessage(t1, 2)

        y0 = MockMessage(t2, 1)
        y1 = MockMessage(t2, 2)

        filter_0.signalMessage(x0)
        assert len(collector) == 0

        filter_1.signalMessage(y1)
        assert len(collector) == 0

        filter_0.signalMessage(y0)
        assert len(collector) == 1
        assert collector[0] == (y0, y1)

        filter_1.signalMessage(x1)
        assert len(collector) == 1
        assert collector[0] == (y0, y1)

    def test_time_synchronizer_shifted_time_signalling(self):
        collector = []

        filter_0 = MockFilter()
        filter_1 = MockFilter()
        ts = TimeSynchronizer([filter_0, filter_1], 10)
        ts.registerCallback(
            functools.partial(
                self.collector_callback,
                collector=collector,
            )
        )

        t1 = 0
        t2 = 1

        x0 = MockMessage(t1, 1)
        x1 = MockMessage(t1, 2)

        y0 = MockMessage(t2, 1)
        y1 = MockMessage(t2, 2)

        filter_0.signalMessage(x0)
        assert len(collector) == 0

        filter_0.signalMessage(y0)
        assert len(collector) == 0

        filter_1.signalMessage(x1)
        assert len(collector) == 1
        assert collector[0] == (x0, x1)

        filter_1.signalMessage(y1)
        assert len(collector) == 2
        assert collector[0] == (x0, x1)
        assert collector[1] == (y0, y1)

    def test_time_synchronizer_callback_raises(self):
        # An exception raised by a user callback must not leave the lock
        # held, otherwise every later add() would block forever.
        filter_0 = MockFilter()
        filter_1 = MockFilter()
        ts = TimeSynchronizer([filter_0, filter_1], 10)

        def raising_cb(msg0, msg1):
            raise RuntimeError('callback failure')

        conn = ts.registerCallback(raising_cb)
        filter_0.signalMessage(MockMessage(1, 1))
        with self.assertRaises(RuntimeError):
            filter_1.signalMessage(MockMessage(1, 2))
        self.assertFalse(ts.lock.locked())

        # The synchronizer keeps working afterwards, and does not signal
        # the set whose callback raised a second time
        ts.unregisterCallback(conn)
        collector = []
        ts.registerCallback(
            functools.partial(
                self.collector_callback,
                collector=collector,
            )
        )
        x0 = MockMessage(2, 1)
        x1 = MockMessage(2, 2)
        filter_0.signalMessage(x0)
        self.assertEqual(collector, [])
        filter_1.signalMessage(x1)
        self.assertEqual(collector, [(x0, x1)])


if __name__ == '__main__':
    suite = unittest.TestSuite()
    suite.addTest(TestDirected('test_time_synchronizer_queue_lentgth'))
    suite.addTest(TestDirected('test_time_synchronizer_drop_old_messages'))
    suite.addTest(TestDirected('test_time_synchronizer_shifted_time_signalling'))
    suite.addTest(TestDirected('test_time_synchronizer_callback_raises'))
    unittest.TextTestRunner(verbosity=2).run(suite)

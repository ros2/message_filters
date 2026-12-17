# Copyright 2026, Open Source Robotics Foundation, Inc. All rights reserved.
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

import unittest

from message_filters.data_filter import DataComparisonHandler, DataFilter
from message_filters.delta_filter import FieldGetter
from message_filters.simple_filter import SimpleFilter

from rclpy.type_support import MsgT

from std_msgs.msg import Header, Int32, String


class MessageCacheHelper:

    def __init__(self):
        self._message_cache = None

    def cache_message(self, message):
        self._message_cache = message

    @property
    def message_cache(self):
        return self._message_cache


class MessageCacheFilterMock(SimpleFilter):

    def __init__(self, message_filter: SimpleFilter):
        super().__init__()
        self._latest_message: MsgT | None = None

        self.connect_input(message_filter=message_filter)

    def connect_input(self, message_filter: SimpleFilter):
        self.incoming_connection = message_filter.registerCallback(self.add)

    def add(self, message: MsgT):
        self._latest_message = message

    @property
    def latest_message(self):
        return self._latest_message


class TestDataComparisonHandler(unittest.TestCase):

    def test_all_positive_checks(self):
        handler = DataComparisonHandler(
            positive_checks=[lambda _: True] * 3
        )

        assert handler.message_fits(None)

    def test_all_negative_checks(self):
        handler = DataComparisonHandler(
            negative_checks=[lambda _: True] * 3
        )

        assert not handler.message_fits(None)

    def test_non_positive_check(self):
        handler = DataComparisonHandler(
            positive_checks=[lambda _: False]
        )

        assert not handler.message_fits(None)

    def test_non_negative_check(self):
        handler = DataComparisonHandler(
            negative_checks=[lambda _: False]
        )

        assert handler.message_fits(None)

    def test_one_positive_one_negative_check(self):
        handler = DataComparisonHandler(
            positive_checks=[lambda _: True],
            negative_checks=[lambda _: True],
        )

        assert not handler.message_fits(None)

    def test_one_positive_one_non_negative_check(self):
        handler = DataComparisonHandler(
            positive_checks=[lambda _: True],
            negative_checks=[lambda _: False],
        )

        assert handler.message_fits(None)

    def test_one_non_positive_one_non_negative_check(self):
        handler = DataComparisonHandler(
            positive_checks=[lambda _: False],
            negative_checks=[lambda _: False],
        )

        assert not handler.message_fits(None)


class TestDataFilter(unittest.TestCase):

    def test_equal_check(self):
        data_filter = DataFilter(
            positive_checks=[
                lambda message: message.data == 'a'
            ]
        )

        cache_filter = MessageCacheFilterMock(
            message_filter=data_filter
        )

        msg = String(data='a')
        data_filter.add(msg)
        self.assertEqual(cache_filter.latest_message, msg)

    def test_logical_and(self):
        data_filter = DataFilter(
            positive_checks=[
                lambda message: 'a' in message.data,
                lambda message: 'aa' in message.data,
            ]
        )

        cache_filter = MessageCacheFilterMock(
            message_filter=data_filter
        )

        msg = String(data='aa')
        data_filter.add(msg)
        self.assertEqual(cache_filter.latest_message, msg)

    def test_val_inside_interval(self):
        data_filter = DataFilter(
            positive_checks=[
                lambda message: 0 < message.data < 11
            ]
        )

        cache_filter = MessageCacheFilterMock(
            message_filter=data_filter
        )

        msg = Int32(data=0)
        data_filter.add(msg)
        self.assertEqual(cache_filter.latest_message, None)

        msg = Int32(data=11)
        data_filter.add(msg)
        self.assertEqual(cache_filter.latest_message, None)

        msg = Int32(data=10)
        data_filter.add(msg)
        self.assertEqual(cache_filter.latest_message, msg)

    def test_val_outside_of_interval(self):
        data_filter = DataFilter(
            negative_checks=[
                lambda message: 0 < message.data < 11
            ]
        )

        cache_filter = MessageCacheFilterMock(
            message_filter=data_filter
        )

        msg = Int32(data=10)
        data_filter.add(msg)
        self.assertEqual(cache_filter.latest_message, None)

        msg_1 = Int32(data=0)
        data_filter.add(msg_1)
        self.assertEqual(cache_filter.latest_message, msg_1)

        msg_2 = Int32(data=11)
        data_filter.add(msg_2)
        self.assertEqual(cache_filter.latest_message, msg_2)

    def test_non_negative_header(self):
        data_filter = DataFilter(
            positive_checks=[
                lambda message: FieldGetter.get_field_by_path(message, 'stamp.sec') >= 0,
                lambda message: FieldGetter.get_field_by_path(message, 'stamp.nanosec') >= 0,
            ]
        )

        cache_filter = MessageCacheFilterMock(
            message_filter=data_filter
        )

        header_msg = Header()
        data_filter.add(header_msg)
        self.assertEqual(cache_filter.latest_message, header_msg)

    def test_positive_header(self):
        data_filter = DataFilter(
            positive_checks=[
                lambda message: FieldGetter.get_field_by_path(message, 'stamp.sec') > 0,
                lambda message: FieldGetter.get_field_by_path(message, 'stamp.nanosec') > 0,
            ]
        )

        cache_filter = MessageCacheFilterMock(
            message_filter=data_filter
        )

        header_msg = Header()
        data_filter.add(header_msg)
        self.assertEqual(cache_filter.latest_message, None)

    def test_include_callbacks(self):
        include_message_cache = MessageCacheHelper()
        exclude_message_cache = MessageCacheHelper()

        data_filter = DataFilter(
            positive_checks=[
                lambda _: True
            ],
            include_callbacks=[include_message_cache.cache_message],
            exclude_callbacks=[exclude_message_cache.cache_message],
        )

        msg = String(data='a')
        data_filter.add(msg)

        self.assertEqual(include_message_cache.message_cache, msg)
        self.assertEqual(exclude_message_cache.message_cache, None)

    def test_exclude_callbacks(self):
        include_message_cache = MessageCacheHelper()
        exclude_message_cache = MessageCacheHelper()

        data_filter = DataFilter(
            negative_checks=[
                lambda _: True
            ],
            include_callbacks=[include_message_cache.cache_message],
            exclude_callbacks=[exclude_message_cache.cache_message],
        )

        msg = String(data='a')
        data_filter.add(msg)

        self.assertEqual(include_message_cache.message_cache, None)
        self.assertEqual(exclude_message_cache.message_cache, msg)

    def test_filter_input(self):
        simple_filter = SimpleFilter()

        data_filter = DataFilter(
            positive_checks=[
                lambda _: True
            ],
            message_filter=simple_filter,
        )

        cache_filter = MessageCacheFilterMock(
            message_filter=data_filter
        )

        msg = String(data='a')
        simple_filter.signalMessage(msg)

        self.assertEqual(cache_filter.latest_message, msg)


if __name__ == '__main__':
    suite = unittest.TestSuite()

    suite.addTest(TestDataComparisonHandler('test_all_positive_checks'))
    suite.addTest(TestDataComparisonHandler('test_all_negative_checks'))
    suite.addTest(TestDataComparisonHandler('test_one_positive_one_negative_check'))
    suite.addTest(TestDataComparisonHandler('test_one_positive_one_non_negative_check'))
    suite.addTest(TestDataComparisonHandler('test_one_non_positive_one_non_negative_check'))
    suite.addTest(TestDataComparisonHandler('test_non_positive_check'))
    suite.addTest(TestDataComparisonHandler('test_non_negative_check'))

    suite.addTest(TestDataFilter('test_equal_check'))
    suite.addTest(TestDataFilter('test_logical_and'))
    suite.addTest(TestDataFilter('test_val_inside_interval'))
    suite.addTest(TestDataFilter('test_val_outside_of_interval'))
    suite.addTest(TestDataFilter('test_non_negative_header'))
    suite.addTest(TestDataFilter('test_positive_header'))
    suite.addTest(TestDataFilter('test_include_callbacks'))
    suite.addTest(TestDataFilter('test_exclude_callbacks'))
    suite.addTest(TestDataFilter('test_filter_input'))

    unittest.TextTestRunner(verbosity=2).run(suite)

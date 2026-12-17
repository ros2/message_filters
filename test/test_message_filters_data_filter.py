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

from message_filters.cache import Cache
from message_filters.data_filter import DataComparisonHandler, DataFilter
from message_filters.delta_filter import FieldGetter

from std_msgs.msg import Header, Int32, String


class TestDataComparisonHadler(unittest.TestCase):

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

        cache_filter = Cache(
            message_filter=data_filter,
            allow_headerless=True,
        )

        msg = String(data='a')
        data_filter.add(msg)
        self.assertEqual(cache_filter.cache_msgs, [msg])

    def test_logical_and(self):
        data_filter = DataFilter(
            positive_checks=[
                lambda message: 'a' in message.data,
                lambda message: 'aa' in message.data,
            ]
        )

        cache_filter = Cache(
            message_filter=data_filter,
            allow_headerless=True,
        )

        msg = String(data='aa')
        data_filter.add(msg)
        self.assertEqual(cache_filter.cache_msgs, [msg])

    def test_val_inside_interval(self):
        data_filter = DataFilter(
            positive_checks=[
                lambda message: 0 < message.data < 11
            ]
        )

        cache_filter = Cache(
            message_filter=data_filter,
            allow_headerless=True,
        )

        msg = Int32(data=0)
        data_filter.add(msg)
        self.assertEqual(cache_filter.cache_msgs, [])

        msg = Int32(data=11)
        data_filter.add(msg)
        self.assertEqual(cache_filter.cache_msgs, [])

        msg = Int32(data=10)
        data_filter.add(msg)
        self.assertEqual(cache_filter.cache_msgs, [msg])

    def test_val_outside_of_interval(self):
        data_filter = DataFilter(
            negative_checks=[
                lambda message: 0 < message.data < 11
            ]
        )

        cache_filter = Cache(
            message_filter=data_filter,
            allow_headerless=True,
        )

        msg = Int32(data=10)
        data_filter.add(msg)
        self.assertEqual(cache_filter.cache_msgs, [])

        msg_1 = Int32(data=0)
        data_filter.add(msg_1)
        self.assertEqual(cache_filter.cache_msgs, [msg_1])

        msg_2 = Int32(data=11)
        data_filter.add(msg_2)
        self.assertEqual(cache_filter.cache_msgs, [msg_2])

    def test_non_negative_header(self):
        data_filter = DataFilter(
            positive_checks=[
                lambda message: FieldGetter.get_field_by_path(message, 'stamp.sec') >= 0,
                lambda message: FieldGetter.get_field_by_path(message, 'stamp.nanosec') >= 0,
            ]
        )
        cache_filter = Cache(
            message_filter=data_filter,
            allow_headerless=True,
        )

        header_msg = Header()
        data_filter.add(header_msg)
        self.assertEqual(cache_filter.cache_msgs, [header_msg])

    def test_positive_header(self):
        data_filter = DataFilter(
            positive_checks=[
                lambda message: FieldGetter.get_field_by_path(message, 'stamp.sec') > 0,
                lambda message: FieldGetter.get_field_by_path(message, 'stamp.nanosec') > 0,
            ]
        )
        cache_filter = Cache(
            message_filter=data_filter,
            allow_headerless=True,
        )

        header_msg = Header()
        data_filter.add(header_msg)
        self.assertEqual(cache_filter.cache_msgs, [])


if __name__ == '__main__':
    suite = unittest.TestSuite()

    suite.addTest(TestDataComparisonHadler('test_all_positive_checks'))
    suite.addTest(TestDataComparisonHadler('test_all_negative_checks'))
    suite.addTest(TestDataComparisonHadler('test_one_positive_one_negative_check'))
    suite.addTest(TestDataComparisonHadler('test_one_positive_one_non_negative_check'))
    suite.addTest(TestDataComparisonHadler('test_one_non_positive_one_non_negative_check'))

    suite.addTest(TestDataFilter('test_equal_check'))
    suite.addTest(TestDataFilter('test_logical_and'))
    suite.addTest(TestDataFilter('test_val_inside_interval'))
    suite.addTest(TestDataFilter('test_val_outside_of_interval'))
    suite.addTest(TestDataFilter('test_non_negative_header'))
    suite.addTest(TestDataFilter('test_positive_header'))

    unittest.TextTestRunner(verbosity=2).run(suite)

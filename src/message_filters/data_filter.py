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


from typing import Callable

from message_filters.delta_filter import ComparisonFilter, ComparisonHandler
from message_filters.simple_filter import SimpleFilter

from rclpy.type_support import MsgT


class DataComparisonHandler(ComparisonHandler):
    """
    Implements data-based message filtration.

    Evaluates incoming messages against lists of positive and negative checks.
    A message is accepted if it satisfies all ``positive_checks`` and none of the
    ``negative_checks``.
    """

    def __init__(
        self,
        positive_checks: list[Callable[[MsgT], bool]] | None = None,
        negative_checks: list[Callable[[MsgT], bool]] | None = None,
    ):
        """
        Construct a DataComparisonHandler.

        :param positive_checks: A list of callable predicates that must all return ``True``
            for a message to be accepted. Defaults to None (no positive checks enforced).
        :param negative_checks: A list of callable predicates that must all return ``False``
            for a message to be accepted. Defaults to None (no negative checks enforced).
        """
        super().__init__()

        self._positive_checks = positive_checks or []
        self._negative_checks = negative_checks or []

    def message_fits(self, message: MsgT) -> bool:
        """
        Evaluate if the incoming message satisfies all positive and negative checks.

        :param message: The incoming message to evaluate.
        :return: True if all positive checks pass and no negative checks pass, False otherwise.
        :rtype: bool
        """
        return all(positive_check(message) for positive_check in self._positive_checks) and \
            not any(negative_check(message) for negative_check in self._negative_checks)


class DataFilter(ComparisonFilter):
    """
    ROS 2 Data filter.

    Given a stream of messages, the message is passed down to the next filter
    if it satisfies all predicates in ``positive_checks`` and fails all predicates
    in ``negative_checks``.
    """

    def __init__(
        self,
        positive_checks: list[Callable[[MsgT], bool]] | None = None,
        negative_checks: list[Callable[[MsgT], bool]] | None = None,
        message_filter: SimpleFilter | None = None,
        *,
        include_callbacks: list[Callable[[MsgT], None]] | None = None,
        exclude_callbacks: list[Callable[[MsgT], None]] | None = None,
    ):
        """
        Construct a DataFilter.

        :param positive_checks: A list of callable predicates that must all return ``True``
            for an incoming message to be accepted and forwarded. Defaults to None.
        :param negative_checks: A list of callable predicates that must all return ``False``
            for an incoming message to be accepted and forwarded. Defaults to None.
        :param message_filter: A message filter to connect this filter to as a follow up.
        :param include_callbacks: A list of callables invoked with each incoming message
            that passes the filter checks. Defaults to None.
        :param exclude_callbacks: A list of callables invoked with each incoming message
            that fails the filter checks and is dropped. Defaults to None.
        """
        super().__init__(
            DataComparisonHandler(
                positive_checks=positive_checks,
                negative_checks=negative_checks,
            ),
            message_filter,
        )
        self._include_callbacks = include_callbacks
        self._exclude_callbacks = exclude_callbacks

    def add(self, message: MsgT):
        """
        Process an incoming message.

        If the message passes the checks, it is forwarded via ``signalMessage`` and
        each registered include callback is invoked with the message. Otherwise, each
        registered exclude callback is invoked with the message.

        :param message: The incoming message to evaluate and forward or drop.
        """
        if self.message_fits(message):
            self.signalMessage(message)
            if self._include_callbacks is not None:
                for callback in self._include_callbacks:
                    callback(message)
        elif self._exclude_callbacks is not None:
            for callback in self._exclude_callbacks:
                callback(message)

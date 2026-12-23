^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package message_filters
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

8.1.1 (2026-12-23)
------------------
* Use message_filter instead of the deprecated f argument in tests (`#372 <https://github.com/ros2/message_filters/issues/372>`_)
  The Cache f argument was deprecated in favor of message_filter, and the
  chain and delta filter tests still used it, which made pytest report a
  DeprecationWarning for each call.
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* rates\_ vector out of channel order (`#111 <https://github.com/ros2/message_filters/issues/111>`_)
  * rates\_ vector out of channel order when user-specified RateConfig vector provided
  * Fix LatestTime rate config handling and add RateConfig constructors
  Skip slots without a computed rate in find_pivot before using their
  timestamps, copy rate_configs\_ in the copy assignment operator so
  configs survive the copy into the Synchronizer, and do not use the
  clock to build the placeholder rates so construction with a null clock
  no longer crashes.
  Add a constructor taking one RateConfig for all message types and a
  variadic constructor taking one RateConfig per message type; a wrong
  number of configs is a compile-time error. Deprecate setRateConfig,
  setRateConfigPerMessage and setClock in favor of passing the configs
  and clock to the constructor, and have setRateConfigPerMessage log an
  error instead of applying a vector whose size is neither 1 nor the
  number of message types.
  Add a test where the slowest topic delivers twice before the others
  start, which previously indexed past the end of rates\_, and tests for
  the new constructors and for construction with a null clock. The test
  fixture now passes the clock to the constructor instead of calling
  setClock.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
  * Make the LatestTime ChangeRate tests repeatable
  ChangeRateLeading and ChangeRateTrailing kept their message index in a
  function-local static, so it carried over between runs of the same test
  in one process (e.g. --gtest_repeat), making later runs fail and then
  index past the end of the message vector. Use a local variable instead.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
  * Test that each message type gets its own LatestTime RateConfig
  With regular message periods the RateConfigs have no observable effect,
  so give two message types an irregular start and different
  rate_ema_alpha values, and check that the one with the higher alpha
  becomes the pivot. Start the message types out of channel order so that
  filling the rates in arrival order (`#110 <https://github.com/ros2/message_filters/issues/110>`_) would hand the wrong config
  to a channel.
  Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
  ---------
  Co-authored-by: Chris Lalancette <clalancette@gmail.com>
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Use binary search for Python Cache timestamp queries (`#369 <https://github.com/ros2/message_filters/issues/369>`_)
  Reuse the timestamp order maintained by Cache.add(). Use the left and right insertion points to keep interval boundaries inclusive and preserve arrival order for duplicate timestamps.
* Add missing <algorithm> includes (`#367 <https://github.com/ros2/message_filters/issues/367>`_)
  exact_time.hpp uses std::for_each and signal9.hpp uses std::find without
  including <algorithm>. This breaks the Windows build once the header is
  no longer pulled in transitively by the generated message headers.
* Contributors: Alejandro Hernández Cordero, Chris Lalancette, Drag0nM, andermi

8.1.0 (2026-12-11)
------------------
* Release the TimeSynchronizer lock when a callback raises (`#366 <https://github.com/ros2/message_filters/issues/366>`_)
  TimeSynchronizer.add() took its lock with acquire() and released it at
  the end of the method, so an exception raised by a user callback left
  the lock held and every later add() blocked forever. Hold it with a
  context manager, as ApproximateTimeSynchronizer already does.
  Take the matched set out of the queues before signalling it, so a set
  whose callback raised is not signalled again with the next message.
* Run test_policies in an isolated ROS domain (`#364 <https://github.com/ros2/message_filters/issues/364>`_)
* Stop using deprecated rclpy ROSClock (`#362 <https://github.com/ros2/message_filters/issues/362>`_)
  `ROSClock` has been deprecated since
  https://github.com/ros2/rclpy/pull/1627 (Lyrical) in favor of
  `Clock(clock_type=ClockType.ROS_TIME)`, and it is being removed in
  Rolling.
* Use the offset stamp for the new message in ApproximateTimeSynchronizer (`#358 <https://github.com/ros2/message_filters/issues/358>`_)
  The new message is stored under its stamp minus queue_offset, but the
  candidate set used the raw stamp for it. The tolerance check and the
  lookup then failed whenever the message from an offset input arrived
  after its partners, so those sets were never signalled.
  Co-authored-by: Alejandro Hernandez Cordero <ahcorde@gmail.com>
* Remove ROS 1 leftovers (`#357 <https://github.com/ros2/message_filters/issues/357>`_)
* Keep the Python Cache sorted by time stamp (`#356 <https://github.com/ros2/message_filters/issues/356>`_)
  Cache.add() said it inserts sorted but appended each message, and the
  ring buffer dropped the first one received. When messages arrive out of
  order, getLatestTime(), getOldestTime(), getLast() and
  getElemBeforeTime() then returned the wrong messages, and the cache
  could evict a newer message while keeping an older one. The C++ Cache
  keeps its deque ordered by stamp.
  Insert at the sorted position with bisect, after any messages with the
  same stamp, and drop the oldest stamp when the cache is full.
* 186 (Part 3) Python: Interfaces refactoring. Add few more docstrings. Deprecate some constructor arguments. Raise RuntimeError in Cache. (`#350 <https://github.com/ros2/message_filters/issues/350>`_)
  * (`#186 <https://github.com/ros2/message_filters/issues/186>`_) Utilities: Add utilities.py file
  * (`#186 <https://github.com/ros2/message_filters/issues/186>`_) Cache: Add docstings. Throw a RuntimeError when trying to cache a message without a header and with allow_headerless=False. Same behavior as a C++ implementation
  * (`#186 <https://github.com/ros2/message_filters/issues/186>`_) (Approximate)TimeSynchronizer: Update interfaces in time_synchronizer.py. Add docstrings
  ---------
* Use ament_cmake_ros_core::ament_ros_defaults for language standards (`#338 <https://github.com/ros2/message_filters/issues/338>`_) (`#353 <https://github.com/ros2/message_filters/issues/353>`_)
  Co-authored-by: Aadil Khan <aadilkhan152138@gmail.com>
* 186 (Part 2) Python: Interfaces refactoring. Docstrings addition. (`#349 <https://github.com/ros2/message_filters/issues/349>`_)
* Use simulated time in the LatestTime Leading and Trailing tests. (`#352 <https://github.com/ros2/message_filters/issues/352>`_)
  These two tests drove the LatestTime policy with a wall-clock
  rclcpp::Rate loop, so the rates the policy measured depended on how
  precisely the test process was scheduled.  The lateness margin is a
  multiple of the running error estimate, which becomes very small after
  a few regular iterations, so a single sleep overshoot on a loaded
  machine was enough to make the fast input look late, switch the pivot,
  and publish one extra time.  This showed up as the callback count
  running one ahead in Rpr__message_filters__ubuntu_resolute_amd64 `#18 <https://github.com/ros2/message_filters/issues/18>`_,
  and reproduces locally by saturating the CPUs.
  Drive all four LatestTimePolicy tests from a simulated clock that is
  advanced by exactly 20ms per iteration, the way the ChangeRate tests
  already did, and move that setup into the fixture so it is shared.
  Co-authored-by: Claude Fable 5.1 <noreply@anthropic.com>
* Remove custom ament_cppcheck usage. (`#351 <https://github.com/ros2/message_filters/issues/351>`_)
  ament_cppcheck has been effectively dead since 2022, when it was disabled for
  the 2.x versions having very long scan times.  We haven't seemed to miss it
  in the intervening 4 years, so I think it is time to stop using it at all.
  Remove the custom ament_cppcheck setup in this repository.
* (`#186 <https://github.com/ros2/message_filters/issues/186>`_) Move python filters to their own separate submodules (`#343 <https://github.com/ros2/message_filters/issues/343>`_)
* Contributors: Aadil Khan, Abderahmane BENALI, Alejandro Hernández Cordero, Chris Lalancette, Christophe Bedard, Pavel Esipov, Rahul Seervi

8.0.5 (2026-10-23)
------------------
* Cleanup headers (`#345 <https://github.com/ros2/message_filters/issues/345>`_)
* Fix TimeSequencer dropping all messages that share the oldest stamp (`#346 <https://github.com/ros2/message_filters/issues/346>`_)
* Register the TimeSequencer and DeltaFilter Python tests (`#347 <https://github.com/ros2/message_filters/issues/347>`_)
* Fix Subscriber with rclcpp::TypeAdapter (`#344 <https://github.com/ros2/message_filters/issues/344>`_)
* Delete old-style ament_export_include_directories() and ament_export_libraries() calls (`#340 <https://github.com/ros2/message_filters/issues/340>`_)
* Remove unused args from Python tutorial main functions (`#339 <https://github.com/ros2/message_filters/issues/339>`_)
* Fix warning (`#335 <https://github.com/ros2/message_filters/issues/335>`_)
* Contributors: Alejandro Hernández Cordero, Francois Gonothi Toure, Manashvi Sharma

8.0.4 (2026-09-10)
------------------
* Fixed doxygen warnings (`#329 <https://github.com/ros2/message_filters/issues/329>`_)
* Include what you use (`#334 <https://github.com/ros2/message_filters/issues/334>`_)
* (`#163 <https://github.com/ros2/message_filters/issues/163>`_) Extend registerCallback section in documentation (`#326 <https://github.com/ros2/message_filters/issues/326>`_)
* Granular rclcpp/rclcpp.hpp also in documentation (`#328 <https://github.com/ros2/message_filters/issues/328>`_)
* Contributors: Alejandro Hernández Cordero, Pavel Esipov

8.0.3 (2026-09-02)
------------------
* MessageTraits: Add support for custom TimeStamp (`#319 <https://github.com/ros2/message_filters/issues/319>`_)
* Reduce compile time in time sequencer (`#323 <https://github.com/ros2/message_filters/issues/323>`_)
* Optimize header include in tests (`#322 <https://github.com/ros2/message_filters/issues/322>`_)
* Improve tests compile time (`#324 <https://github.com/ros2/message_filters/issues/324>`_)
* Contributors: Alejandro Hernández Cordero, Pavel Esipov

8.0.2 (2026-06-29)
------------------
* hygiene sweep: fabs→std::abs, empty {} ctors/dtors → = default, etc (`#315 <https://github.com/ros2/message_filters/issues/315>`_)
* Optimize header include (`#316 <https://github.com/ros2/message_filters/issues/316>`_)
* Missed make_shared and removed redundant virtual (`#314 <https://github.com/ros2/message_filters/issues/314>`_)
* Removed CopyMEssageIfNecessary (`#313 <https://github.com/ros2/message_filters/issues/313>`_)
* const-correct comparisons and migration from typedef to the using (`#312 <https://github.com/ros2/message_filters/issues/312>`_)
* replaced the raw new CallbackHelperT(...) with a single std::make_shared in signalX.hpp (`#311 <https://github.com/ros2/message_filters/issues/311>`_)
* typedefs to using and std::bind to lambdas (`#310 <https://github.com/ros2/message_filters/issues/310>`_)
* Tutorials: Add DeltaFilter C++ tutorial (`#304 <https://github.com/ros2/message_filters/issues/304>`_)
* Contributors: Alejandro Hernández Cordero, Pavel Esipov

8.0.1 (2026-05-13)
------------------
* Avoid vector assignment in message_filters signal callback (`#292 <https://github.com/ros2/message_filters/issues/292>`_)
* Contributors: Maurice Alexander Purnawan

8.0.0 (2026-05-06)
------------------
* fix tutorials table of contents fix input aligner type hint (`#290 <https://github.com/ros2/message_filters/issues/290>`_)
* feat(python): add python implementation of InputAligner  (`#283 <https://github.com/ros2/message_filters/issues/283>`_)
* Cleanup headers and removed deadcode (`#284 <https://github.com/ros2/message_filters/issues/284>`_)
* C++20 style (`#272 <https://github.com/ros2/message_filters/issues/272>`_)
* (`#221 <https://github.com/ros2/message_filters/issues/221>`_) Tutorials: Add DeltaFilter Python tutorial (`#277 <https://github.com/ros2/message_filters/issues/277>`_)
* Contributors: Alejandro Hernández Cordero, Pavel Esipov, YANG Zhenfei

7.3.8 (2026-04-09)
------------------
* DeltaFilter(C++): Add DeltaFilter class. Add tests (`#273 <https://github.com/ros2/message_filters/issues/273>`_) (`#273 <https://github.com/ros2/message_filters/issues/273>`_)
* Removed dead code
* Improvements and more test coverage
* Contributors: Alejandro Hernandez Cordero, Pavel Esipov

7.3.7 (2026-03-24)
------------------
* Use new ROSIDL aggregate CMake target
* Tutorials minor fixers: Replace the TODOs with the actual links to other tutorials as required. Rename Approximate-Tyme tutorial to Approximate-Time (`#266 <https://github.com/ros2/message_filters/issues/266>`_)
* Tutorials: Add LatestTime synchronization policy tutorial (`#266 <https://github.com/ros2/message_filters/issues/266>`_)
* Tutorials: Approximate-Synchronizer: Label CMake code blocks with the right language markings
* Tutorials: Add C++ tutorial for Approximate Epsilon Time Sync policy
* DeltaFilter(Python): Add DeltaFilter for Python. Add tests. Add docstring to filters and comparison handlers (`#252 <https://github.com/ros2/message_filters/issues/252>`_)
* remove setup.py (`#257 <https://github.com/ros2/message_filters/issues/257>`_)
* (`#246 <https://github.com/ros2/message_filters/issues/246>`_, `#186 <https://github.com/ros2/message_filters/issues/186>`_) Subscriber(Python): Add callback_group, event_callbacks, qos_overriding_options, raw and content_filter_options arguments to __init_\_. (`#251 <https://github.com/ros2/message_filters/issues/251>`_)
* Contributors: Emerson Knapp, EsipovPA, Michael Carlstrom, Pavel Esipov

7.3.6 (2026-02-04)
------------------
* Add kwargs passing from Subscriber to node.create_subscription (`#247 <https://github.com/ros2/message_filters/issues/247>`_)
  Fixes callers that use callback_group
* Contributors: Alex Spitzer

7.3.5 (2026-01-15)
------------------
* Get topic name from base class to propagate remaps (`#68 <https://github.com/ros2/message_filters/issues/68>`_)
* `#130 <https://github.com/ros2/message_filters/issues/130>`_ add simple filter tutorial for cpp (`#239 <https://github.com/ros2/message_filters/issues/239>`_)
* `#200 <https://github.com/ros2/message_filters/issues/200>`_ fix inconsistensy between cpp and python exact time synchronizer impl (`#238 <https://github.com/ros2/message_filters/issues/238>`_)
* Add simple filter tutorials (`#226 <https://github.com/ros2/message_filters/issues/226>`_)
* Contributors: Erwin L., Pavel Esipov

7.3.4 (2025-11-12)
------------------
* Update subscription callback signatures (`#222 <https://github.com/ros2/message_filters/issues/222>`_)
* Add chain tutorial python (`#219 <https://github.com/ros2/message_filters/issues/219>`_)
* Change function signature for Python Subscriber class (`#220 <https://github.com/ros2/message_filters/issues/220>`_)
* Contributors: Pavel Esipov, Samuel Foo Enze, mini-1235

7.3.3 (2025-10-15)
------------------
* Add Python implementation for a Chain filter (`#213 <https://github.com/ros2/message_filters/issues/213>`_)
* Contributors: Pavel Esipov

7.3.2 (2025-10-03)
------------------
* Fix comparison of different time sources in C++ TimeSequencer (`#202 <https://github.com/ros2/message_filters/issues/202>`_)
* Some fixes to documentation (`#208 <https://github.com/ros2/message_filters/issues/208>`_)
* Create a Chain class tutorial for C++ (`#203 <https://github.com/ros2/message_filters/issues/203>`_)
* Contributors: Alejandro Hernández Cordero, Johannes Böhm, Pavel Esipov

7.3.1 (2025-09-17)
------------------
* get rid of deprecated rclcpp::spin_some(). (`#201 <https://github.com/ros2/message_filters/issues/201>`_)
* Contributors: Tomoya Fujita

7.3.0 (2025-07-29)
------------------
* Add 'Cache (C++)' tutorial (`#196 <https://github.com/ros2/message_filters/issues/196>`_)
* cache.hpp: Add allow_headerless (`#195 <https://github.com/ros2/message_filters/issues/195>`_)
* Simplify method call (`#194 <https://github.com/ros2/message_filters/issues/194>`_)
* Contributors: Alejandro Hernández Cordero, Pavel Esipov

7.2.2 (2025-07-01)
------------------
* Fix cache tutorial: added tab extension (`#190 <https://github.com/ros2/message_filters/issues/190>`_)
* Add tutorial for Cache filter for Python (`#185 <https://github.com/ros2/message_filters/issues/185>`_)
* Contributors: Alejandro Hernández Cordero, Pavel Esipov

7.2.1 (2025-05-14)
------------------
* fix cmake deprecation (`#182 <https://github.com/ros2/message_filters/issues/182>`_)
* update documentation (`#180 <https://github.com/ros2/message_filters/issues/180>`_)
* Removed missing pragma (`#179 <https://github.com/ros2/message_filters/issues/179>`_)
* Removed Subscriber deprecation (`#177 <https://github.com/ros2/message_filters/issues/177>`_)
* Removed deprecated headers (`#176 <https://github.com/ros2/message_filters/issues/176>`_)
* Use warning instead of warn (`#178 <https://github.com/ros2/message_filters/issues/178>`_)
* Contributors: Alejandro Hernández Cordero, mosfet80

7.2.0 (2025-04-25)
------------------
* Docs - Remove C++ implementation limit of 9 channels (`#174 <https://github.com/ros2/message_filters/issues/174>`_)
* Contributors: Patrick Roncagliolo

7.1.0 (2025-04-08)
------------------
* Removed windows warnings (`#171 <https://github.com/ros2/message_filters/issues/171>`_)
* More generic subscriber implementation using NodeInterfaces from rclcpp (`#113 <https://github.com/ros2/message_filters/issues/113>`_)
* Contributors: Alejandro Hernández Cordero, Dominik

7.0.2 (2025-03-13)
------------------
* Feature/time sequencer python (`#156 <https://github.com/ros2/message_filters/issues/156>`_)
* Add sync_arrival_time flag to ApproximateTimeSynchronizer (`#166 <https://github.com/ros2/message_filters/issues/166>`_)
* fix: add `rclcpp::shutdown` (`#167 <https://github.com/ros2/message_filters/issues/167>`_)
* Contributors: Kalvik, Saif Sidhik, Yuyuan Yuan

7.0.1 (2025-01-31)
------------------
* fix typo: Cache.getLastestTime -> Cache.getLatestTime (`#165 <https://github.com/ros2/message_filters//issues/165>`_)
* Contributors: Michal Staniaszek

7.0.0 (2024-12-20)
------------------
* Add temporal offset between topics between ApproximateTimeSynchronizer (`#154 <https://github.com/ros2/message_filters/issues/154>`_)
* Remove CODEOWNERS and mirror-rolling-to-master workflow. (`#158 <https://github.com/ros2/message_filters/issues/158>`_)
* Contributors: Chris Lalancette, Clément Chupin

6.0.7 (2024-11-20)
------------------
* Updated Python docs (`#150 <https://github.com/ros2/message_filters/issues/150>`_)
* Contributors: Alejandro Hernández Cordero

6.0.6 (2024-10-16)
------------------
* Adds an input aligner filter (`#148 <https://github.com/ros2/message_filters/issues/148>`_)
* Stop using python_cmake_module. (`#114 <https://github.com/ros2/message_filters/issues/114>`_)
* Contributors: Chris Lalancette, Sascha Arnold, Alejandro Hernández Cordero

6.0.5 (2024-10-03)
------------------
* Fix the wording in the deprecation messages. (`#144 <https://github.com/ros2/message_filters/issues/144>`_)
* Contributors: Chris Lalancette

6.0.4 (2024-08-19)
------------------
* Apply some simplifications and deduplications to ExactTime sync policy (`#142 <https://github.com/ros2/message_filters/issues/142>`_)
* Minor fixes for `#93 <https://github.com/ros2/message_filters/issues/93>`_ (`#143 <https://github.com/ros2/message_filters/issues/143>`_)
* Bugfix/segfault when getting surrounding interval of empty cache (`#116 <https://github.com/ros2/message_filters/issues/116>`_)
* Contributors: Christopher Wecht, Matthias Holoch

6.0.3 (2024-07-31)
------------------
* Migrate to C++11 variadic templates (`#93 <https://github.com/ros2/message_filters/issues/93>`_)
* [LatestTimeSync] Fix crash when Synchronizeris started before the messges are available. (`#137 <https://github.com/ros2/message_filters/issues/137>`_)
* Contributors: Christopher Wecht, Dr. Denis

6.0.2 (2024-07-29)
------------------
* Fix cppcheck warning on Windwos (`#138 <https://github.com/ros2/message_filters/issues/138>`_)
* Adding ament_lint_common (`#120 <https://github.com/ros2/message_filters/issues/120>`_)
* Contributors: Alejandro Hernández Cordero, Lucas Wendland

6.0.1 (2024-07-19)
------------------
* Deprecating all C headers (`#135 <https://github.com/ros2/message_filters/issues/135>`_)
* Cleanups (`#134 <https://github.com/ros2/message_filters/issues/134>`_)
* fix link of index.rst in README.md (`#133 <https://github.com/ros2/message_filters/issues/133>`_)
* Contributors: Alejandro Hernández Cordero, Iván López Broceño, Lucas Wendland

6.0.0 (2024-06-26)
------------------
* Revert "Adding explicit constructors (`#129 <https://github.com/ros2/message_filters/issues/129>`_)" (`#132 <https://github.com/ros2/message_filters/issues/132>`_)
* Contributors: Chris Lalancette

5.0.0 (2024-06-17)
------------------
* fix: fallback Time used incorrect clock (`#118 <https://github.com/ros2/message_filters/issues/118>`_)
* Adding explicit constructors (`#129 <https://github.com/ros2/message_filters/issues/129>`_)
* Deprecated qos_profile in Subscriber (`#127 <https://github.com/ros2/message_filters/issues/127>`_)
* Adding cpplint (`#125 <https://github.com/ros2/message_filters/issues/125>`_)
* Move Docs From Wiki (`#119 <https://github.com/ros2/message_filters/issues/119>`_)
* Adding lint_cmake (`#126 <https://github.com/ros2/message_filters/issues/126>`_)
* Adding Uncrustify Changes (`#124 <https://github.com/ros2/message_filters/issues/124>`_)
* Adding Copyright Linter (`#122 <https://github.com/ros2/message_filters/issues/122>`_)
* Contributors: Lucas Wendland, Russ

4.12.0 (2024-04-26)
-------------------

4.11.1 (2024-04-16)
-------------------
* Update TimeSynchronizer usage example. (`#115 <https://github.com/ros2/message_filters/issues/115>`_)
* Contributors: rkeating-planted

4.11.0 (2023-12-26)
-------------------
* Remove 'using' keyword in message_filters (`#106 <https://github.com/ros2/message_filters/issues/106>`_)
* Remove the use of ament_target_dependencies. (`#105 <https://github.com/ros2/message_filters/issues/105>`_)
* Fixes pointed out by clang (`#104 <https://github.com/ros2/message_filters/issues/104>`_)
* Contributors: Chris Lalancette

4.10.1 (2023-11-06)
-------------------
* Mark subscription cb parameter const (`#103 <https://github.com/ros2/message_filters/issues/103>`_)
* Contributors: Patrick Roncagliolo

4.10.0 (2023-08-21)
-------------------
* Update the HasHeader check to be more specific. (`#101 <https://github.com/ros2/message_filters/issues/101>`_)
* TypeAdapters support (`#95 <https://github.com/ros2/message_filters/issues/95>`_) (`#96 <https://github.com/ros2/message_filters/issues/96>`_)
* Contributors: Chris Lalancette, Patrick Roncagliolo

4.9.1 (2023-07-11)
------------------
* Cleanup a few minor things in the filters. (`#100 <https://github.com/ros2/message_filters/issues/100>`_)
* Fix python examples (`#99 <https://github.com/ros2/message_filters/issues/99>`_)
* Contributors: Chris Lalancette, Ricardo de Azambuja

4.9.0 (2023-06-07)
------------------
* feat: add signal time functions to ExactTime policy (`#94 <https://github.com/ros2/message_filters/issues/94>`_)
* Contributors: Russ

4.8.0 (2023-04-27)
------------------

4.7.0 (2023-02-13)
------------------
* Update message_filters to C++17. (`#88 <https://github.com/ros2/message_filters/issues/88>`_)
* Fix cache.h std::placeholder namespace (`#87 <https://github.com/ros2/message_filters/issues/87>`_)
* [rolling] Update maintainers - 2022-11-07 (`#85 <https://github.com/ros2/message_filters/issues/85>`_)
* Contributors: Audrow Nash, Chris Lalancette, Haoru Xue

4.6.1 (2022-10-05)
------------------
* Add a simpler aproximate time sync policy: ApproximateEpsilonTime (`#84 <https://github.com/ros2/message_filters/issues/84>`_)
* Contributors: Ivan Santiago Paunovic

4.5.0 (2022-09-13)
------------------
* Add latest time zero-order-hold sync policy (`#73 <https://github.com/ros2/message_filters/issues/73>`_)
* Fix python examples and add a new example in documentation (`#79 <https://github.com/ros2/message_filters/issues/79>`_)
* Mirror rolling to master
* Contributors: Audrow Nash, Carlos Andrés Álvarez Restrepo, andermi

4.4.1 (2022-06-20)
------------------
* Adding fix to subscribe() call with raw node pointer and subscriber options (`#76 <https://github.com/ros2/message_filters/issues/76>`_)
* Corrected function arguments in example description (`#35 <https://github.com/ros2/message_filters/issues/35>`_)
* Contributors: Martin Ganeff, Steve Macenski

4.4.0 (2022-04-29)
------------------

4.3.1 (2022-03-25)
------------------
* Use RCL_ROS_TIME for message_traits::TimeStamp  (`#72 <https://github.com/ros2/message_filters/issues/72>`_)
* Contributors: Kenji Brameld

4.3.0 (2022-03-01)
------------------
* Install includes to include/${PROJECT_NAME} (`#71 <https://github.com/ros2/message_filters/issues/71>`_)
* Update maintainers (`#67 <https://github.com/ros2/message_filters/issues/67>`_)
* Contributors: Audrow Nash, Shane Loretz

4.2.0 (2021-10-18)
------------------
* Suppress rclcpp deprecation warnings in unit tests (`#62 <https://github.com/ros2/message_filters/issues/62>`_)
* Contributors: Abrar Rahman Protyasha

4.1.0 (2021-07-29)
------------------
* Add missing overrides to subscriber.h (`#60 <https://github.com/ros2/message_filters/issues/60>`_)
* Add lifecycle node support (`#59 <https://github.com/ros2/message_filters/issues/59>`_)
* Correct package.xml and CMakeLists.txt (`#58 <https://github.com/ros2/message_filters/issues/58>`_)
* Contributors: Hunter L. Allen, Michel Hidalgo, Rebecca Butler

4.0.0 (2021-05-26)
------------------
* Expose Subscription Options - V2 (`#56 <https://github.com/ros2/message_filters/issues/56>`_)
* Contributors: Audrow Nash

3.2.6 (2021-05-12)
------------------
* Find and export dependencies properly (`#54 <https://github.com/ros2/message_filters/issues/54>`_)
* Contributors: Michel Hidalgo

3.2.5 (2020-12-10)
------------------
* Add pytest.ini so local tests don't display warning (`#47 <https://github.com/ros2/message_filters/issues/47>`_)
* Contributors: Chris Lalancette

3.2.4 (2020-06-03)
------------------
* export targets in a addition to include directories / libraries (`#46 <https://github.com/ros2/message_filters/issues/46>`_)
* Contributors: Dirk Thomas

3.2.3 (2019-11-18)
------------------
* allow custom qos for message filters

3.2.2 (2019-11-08)
------------------
* Fix  unhashable type 'Time' error (`#33 <https://github.com/ros2/message_filters/issues/33>`_)
* Contributors: Jamie Diprose

3.2.1 (2019-10-23)
------------------
* Resolve ambiguity with boost/bind.hpp (`#40 <https://github.com/ros2/message_filters/issues/40>`_)
* Contributors: Shane Loretz

3.2.0 (2019-09-26)
------------------

3.1.2 (2019-05-20)
------------------
* Add .gitignore
* Fix deprecation warning
* Contributors: Jacob Perron

3.1.1 (2019-05-08)
------------------
* changes to avoid deprecated API's (`#26 <https://github.com/ros2/message_filters/issues/26>`_)
* Merge pull request `#25 <https://github.com/ros2/message_filters/issues/25>`_ from ros2/ivanpauno/deprecate-shared-ptr-publish
* adding code import references in comments (`#6 <https://github.com/ros2/message_filters/issues/6>`_)
* Make format string agree with argument type. (`#24 <https://github.com/ros2/message_filters/issues/24>`_)
* Contributors: Steven! Ragnarök, Tully Foote, William Woodall, ivanpauno

3.1.0 (2019-04-14)
------------------
* Added direct dependency on python_cmake_module. (`#19 <https://github.com/ros2/message_filters/issues/19>`_)
* Updated to use Python debug interpreter on Windows. (`#18 <https://github.com/ros2/message_filters/issues/18>`_)
* Contributors: Dirk Thomas, Steven! Ragnarök

3.0.0 (2018-11-22)
------------------
* Move sensor_msgs to be a test dependency. (`#17 <https://github.com/ros2/message_filters/issues/17>`_)
* Fix Duration signature for Windows CI. (`#16 <https://github.com/ros2/message_filters/issues/16>`_)
* Add the ability to use raw pointers in Subscriber (`#14 <https://github.com/ros2/message_filters/issues/14>`_)
* fixed using wrong type of stamp (`#12 <https://github.com/ros2/message_filters/issues/12>`_)
* Add message trait support to frame id of message (`#13 <https://github.com/ros2/message_filters/issues/13>`_)
* Merge pull request `#10 <https://github.com/ros2/message_filters/issues/10>`_ from ros2/fix_windows
* Change argument name to better reflect behavior.
* Fix signedness of some comparisons.
* Correctly export and depend on ament_cmake_ros.
* Cleanup windows warnings.
* Fix visibility control.
* Fix include guards and include order.
* enable message_filters support of python interfaces and tests (`#7 <https://github.com/ros2/message_filters/issues/7>`_)
* Remove references in pointer API calls.
* Remove ROS1 specific connection header info from API.
* demote std_msgs to test dependency
* Update docs to remove nodehandle reference.
* Use Node::SharedPtr instead of Node*
* Make node required as an internal one is required to spin.
* Add noncopyable base class
* Deboostify and change from ros::Time to rclcpp::Time
* Convert to ament_cmake
* Changed invocation to `add` to conform template syntax (`#1388 <https://github.com/ros2/message_filters/issues/1388>`__)
  This change fixes issue `#1383 <https://github.com/ros2/message_filters/issues/1383>`_
* fix sphinx warning (`#1371 <https://github.com/ros2/message_filters/issues/1371>`__)
* Contributors: Dirk Thomas, Ethan Gao, Gary Liu, Jørgen Nordmoen, Michael Carroll, Tully Foote


1.14.2 (2018-06-06)
-------------------

1.14.1 (2018-05-21)
-------------------

1.14.0 (2018-05-21)
-------------------
* change invocation to `add` to conform template syntax (`#1388 <https://github.com/ros/ros_comm/issues/1388>`__)
* fix sphinx warning (`#1371 <https://github.com/ros/ros_comm/issues/1371>`__)

1.13.6 (2018-02-05)
-------------------
* use SteadyTimer in message_filters (`#1247 <https://github.com/ros/ros_comm/issues/1247>`_)
* remove unnecessary xmlrpcpp dependency from message_filters (`#1264 <https://github.com/ros/ros_comm/issues/1264>`_)

1.13.5 (2017-11-09)
-------------------

1.13.4 (2017-11-02)
-------------------

1.13.3 (2017-10-25)
-------------------

1.13.2 (2017-08-15)
-------------------

1.13.1 (2017-07-27)
-------------------

1.13.0 (2017-02-22)
-------------------

1.12.7 (2017-02-17)
-------------------

1.12.6 (2016-10-26)
-------------------
* use boost::bind to bind the callback function (`#906 <https://github.com/ros/ros_comm/pull/906>`_)

1.12.5 (2016-09-30)
-------------------

1.12.4 (2016-09-19)
-------------------

1.12.3 (2016-09-17)
-------------------
* add fast approximate time synchronization in message_filters (in pure Python) (`#802 <https://github.com/ros/ros_comm/issues/802>`_)

1.12.2 (2016-06-03)
-------------------
* allow saving timestamp-less messages to Cache, add getLast method (`#806 <https://github.com/ros/ros_comm/pull/806>`_)

1.12.1 (2016-04-18)
-------------------
* use directory specific compiler flags (`#785 <https://github.com/ros/ros_comm/pull/785>`_)

1.12.0 (2016-03-18)
-------------------

1.11.18 (2016-03-17)
--------------------
* fix compiler warnings

1.11.17 (2016-03-11)
--------------------
* use boost::make_shared instead of new for constructing boost::shared_ptr (`#740 <https://github.com/ros/ros_comm/issues/740>`_)
* add __getattr_\_ to handle sub in message_filters as standard one (`#700 <https://github.com/ros/ros_comm/pull/700>`_)

1.11.16 (2015-11-09)
--------------------

1.11.15 (2015-10-13)
--------------------
* add unregister() method to message_filter.Subscriber (`#683 <https://github.com/ros/ros_comm/pull/683>`_)

1.11.14 (2015-09-19)
--------------------

1.11.13 (2015-04-28)
--------------------

1.11.12 (2015-04-27)
--------------------

1.11.11 (2015-04-16)
--------------------
* implement message filter cache in Python (`#599 <https://github.com/ros/ros_comm/pull/599>`_)

1.11.10 (2014-12-22)
--------------------

1.11.9 (2014-08-18)
-------------------

1.11.8 (2014-08-04)
-------------------

1.11.7 (2014-07-18)
-------------------

1.11.6 (2014-07-10)
-------------------

1.11.5 (2014-06-24)
-------------------

1.11.4 (2014-06-16)
-------------------
* add approximate Python time synchronizer (used to be in camera_calibration) (`#424 <https://github.com/ros/ros_comm/issues/424>`_)

1.11.3 (2014-05-21)
-------------------

1.11.2 (2014-05-08)
-------------------

1.11.1 (2014-05-07)
-------------------
* update API to use boost::signals2 (`#267 <https://github.com/ros/ros_comm/issues/267>`_)

1.11.0 (2014-03-04)
-------------------
* suppress boost::signals deprecation warning (`#362 <https://github.com/ros/ros_comm/issues/362>`_)

1.10.0 (2014-02-11)
-------------------

1.9.54 (2014-01-27)
-------------------

1.9.53 (2014-01-14)
-------------------
* add kwargs for message_filters.Subscriber

1.9.52 (2014-01-08)
-------------------

1.9.51 (2014-01-07)
-------------------
* update code after refactoring into rosbag_storage and roscpp_core (`#299 <https://github.com/ros/ros_comm/issues/299>`_)
* fix segmentation fault on OS X 10.9 (clang / libc++)

1.9.50 (2013-10-04)
-------------------

1.9.49 (2013-09-16)
-------------------

1.9.48 (2013-08-21)
-------------------

1.9.47 (2013-07-03)
-------------------
* check for CATKIN_ENABLE_TESTING to enable configure without tests

1.9.46 (2013-06-18)
-------------------

1.9.45 (2013-06-06)
-------------------
* fix template syntax for signal\_.template addCallback() to work with Intel compiler

1.9.44 (2013-03-21)
-------------------
* fix install destination for dll's under Windows

1.9.43 (2013-03-13)
-------------------
* fix exports of message filter symbols for Windows

1.9.42 (2013-03-08)
-------------------

1.9.41 (2013-01-24)
-------------------

1.9.40 (2013-01-13)
-------------------

1.9.39 (2012-12-29)
-------------------
* first public release for Groovy

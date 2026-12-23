^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package examples_rclcpp_minimal_client
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.23.0 (2026-12-23)
-------------------

0.22.1 (2026-10-23)
-------------------
* Use the SPDX identifier Apache-2.0 in license declarations (`#456 <https://github.com/ros2/examples/issues/456>`_)
* granular rclcpp/rclcpp.hpp and include what you use (`#454 <https://github.com/ros2/examples/issues/454>`_)
* use C++ 20 in default. (`#450 <https://github.com/ros2/examples/issues/450>`_)
* Contributors: Alejandro Hernández Cordero, Michael Carroll, Tomoya Fujita

0.22.0 (2026-05-07)
-------------------

0.21.5 (2026-03-24)
-------------------
* Use new ROSIDL aggregate CMake target (`#444 <https://github.com/ros2/examples/issues/444>`_)
* Contributors: Emerson Knapp

0.21.4 (2026-01-13)
-------------------

0.21.3 (2025-10-17)
-------------------

0.21.2 (2025-07-29)
-------------------
* Fix CMAKE deprecation (`#419 <https://github.com/ros2/examples/issues/419>`_)
* Contributors: mosfet80

0.21.1 (2025-07-01)
-------------------

0.21.0 (2025-04-28)
-------------------

0.20.5 (2025-04-28)
-------------------
* Use target_link_libraries instead of ament_target_dependencies (`#404 <https://github.com/ros2/examples/issues/404>`_)
* Contributors: Shane Loretz

0.20.4 (2024-12-20)
-------------------

0.20.3 (2024-11-20)
-------------------

0.20.2 (2024-07-29)
-------------------

0.20.1 (2024-06-17)
-------------------

0.20.0 (2024-04-26)
-------------------

0.19.3 (2024-04-16)
-------------------

0.19.2 (2024-03-28)
-------------------

0.19.1 (2023-07-11)
-------------------

0.19.0 (2023-04-27)
-------------------

0.18.0 (2023-04-11)
-------------------

0.17.1 (2023-03-01)
-------------------

0.17.0 (2023-02-14)
-------------------
* Update the examples to C++17. (`#353 <https://github.com/ros2/examples/issues/353>`_)
* [rolling] Update maintainers - 2022-11-07 (`#352 <https://github.com/ros2/examples/issues/352>`_)
* Contributors: Audrow Nash, Chris Lalancette

0.16.2 (2022-11-02)
-------------------

0.16.1 (2022-09-13)
-------------------

0.16.0 (2022-04-29)
-------------------

0.15.0 (2022-03-01)
-------------------

0.14.0 (2022-01-14)
-------------------
* Updated maintainers (`#329 <https://github.com/ros2/examples/issues/329>`_)
* Contributors: Aditya Pande

0.13.0 (2021-10-18)
-------------------
* Add example of how to prune old requests in client API (`#322 <https://github.com/ros2/examples/issues/322>`_)
* Contributors: Ivan Santiago Paunovic

0.12.0 (2021-08-05)
-------------------

0.11.2 (2021-04-26)
-------------------

0.11.1 (2021-04-12)
-------------------

0.11.0 (2021-04-06)
-------------------

0.10.3 (2021-03-18)
-------------------

0.10.2 (2021-01-25)
-------------------

0.10.1 (2020-12-10)
-------------------
* Update maintainers (`#292 <https://github.com/ros2/examples/issues/292>`_)
* Contributors: Shane Loretz

0.10.0 (2020-09-21)
-------------------
* Make sure to include what you use in all examples. (`#284 <https://github.com/ros2/examples/issues/284>`_)
* Added common linters (`#265 <https://github.com/ros2/examples/issues/265>`_)
* Contributors: Alejandro Hernández Cordero, Chris Lalancette

0.9.2 (2020-06-01)
------------------

0.9.1 (2020-05-26)
------------------

0.9.0 (2020-04-30)
------------------
* avoid new deprecations (`#267 <https://github.com/ros2/examples/issues/267>`_)
* Restructure rclcpp folders (`#264 <https://github.com/ros2/examples/issues/264>`_)
* Contributors: Marya Belanger, William Woodall

0.8.2 (2019-11-19)
------------------

0.8.1 (2019-10-24)
------------------

0.7.3 (2019-05-29)
------------------

0.7.2 (2019-05-20)
------------------

0.7.1 (2019-05-08)
------------------

0.7.0 (2019-04-14)
------------------

0.6.2 (2019-02-08)
------------------

0.6.0 (2018-11-20)
------------------
* Added semicolons to all RCLCPP and RCUTILS macros. (`#214 <https://github.com/ros2/examples/issues/214>`_)
* Contributors: Chris Lalancette


0.5.1 (2018-06-27)
------------------
* make Mikael Arguedas the maintainer (`#212 <https://github.com/ros2/examples/issues/212>`_)
* Contributors: Mikael Arguedas

0.5.0 (2018-06-26)
------------------

0.4.0 (2017-12-08)
------------------
* Remove node:: namespace (`#192 <https://github.com/ros2/examples/issues/192>`_)
* Use logging (`#190 <https://github.com/ros2/examples/issues/190>`_)
* 0.0.3
* call shutdown before exiting (`#179 <https://github.com/ros2/examples/issues/179>`_)
* 0.0.2
* rename executables with shorter names (`#177 <https://github.com/ros2/examples/issues/177>`_)
* install executables in package specific path `#173 <https://github.com/ros2/examples/issues/173>`_
* use CMAKE_X_STANDARD and check compiler rather than platform
* use same node_names and service names in cpp and python (`#172 <https://github.com/ros2/examples/issues/172>`_)
* add pedantic flag
* use chrono types and literals (`#158 <https://github.com/ros2/examples/issues/158>`_)
* c++14 not c++11 (`#157 <https://github.com/ros2/examples/issues/157>`_)
* fix `#138 <https://github.com/ros2/examples/issues/138>`_ which caused problems on windows because it wasn't cross-platform (`#148 <https://github.com/ros2/examples/issues/148>`_)
* Minimal service and client (`#138 <https://github.com/ros2/examples/issues/138>`_)
* Contributors: Dirk Thomas, Mikael Arguedas, Morgan Quigley, William Woodall, dhood

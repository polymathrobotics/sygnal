# Copyright (c) 2025-present Polymath Robotics, Inc. All rights reserved
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
cmake_minimum_required(VERSION 3.5)

project(sygnal_dbc VERSION 0.1.0 LANGUAGES CXX)

# Umbrella package: depends on the sibling per-subsystem packages that own the generated
# libraries, and keeps the aggregate view of the raw DBCs (database/ + SYGNAL_DBC_DIR).
find_package(ament_cmake REQUIRED)
find_package(sygnal_dbc_cmake REQUIRED)

# Sibling directory name doubles as the library prefix and the package name suffix.
set(_sygnal_dbc_directories cb cb_niro_dcan hpo io mcm vehicles)

# Each subsystem package installs its raw DBCs to share/<package>/database. Read them from
# there rather than the sibling source directories, so this package builds from its own
# directory alone, as its apt package does.
foreach(_directory IN LISTS _sygnal_dbc_directories)
  find_package(dbc_sygnal_${_directory} REQUIRED)
  get_filename_component(_dbc_dir_${_directory} "${dbc_sygnal_${_directory}_DIR}/../database" ABSOLUTE)
endforeach()

# Re-assemble the database/<subsystem>/<Name>.dbc layout SYGNAL_DBC_DIR points at.
foreach(_subsystem cb hpo io mcm vehicles)
  install(
    DIRECTORY ${_dbc_dir_${_subsystem}}/
    DESTINATION share/${PROJECT_NAME}/database/${_subsystem}
    FILES_MATCHING PATTERN "*.dbc"
  )
endforeach()

# Its own package (cb_niro_dcan/) since colcon will not descend into cb/, but the
# installed layout keeps it where consumers expect it.
install(
  DIRECTORY ${_dbc_dir_cb_niro_dcan}/
  DESTINATION share/${PROJECT_NAME}/database/cb/niro_dcan
  FILES_MATCHING PATTERN "*.dbc"
)

# ---- Backwards compatibility -------------------------------------------------
# This package used to build one aggregate library and install every header as
# sygnal_dbc/<prefix>_<name>.h. Both are preserved below: an INTERFACE library named
# sygnal_dbc linking every generated library, and forwarding headers. C symbols were
# unchanged by the split (cantools was already given --database-name <prefix>_<name>),
# so existing consumers need no changes. New code should use <lib>/<lib>.hpp and link
# dbc_sygnal_<subsystem>::<lib> directly.

set(_compat_include_dir ${CMAKE_CURRENT_BINARY_DIR}/compat_include)
set(_compat_header_dir ${_compat_include_dir}/${PROJECT_NAME})
file(MAKE_DIRECTORY ${_compat_header_dir})

add_library(${PROJECT_NAME} INTERFACE)

foreach(_directory IN LISTS _sygnal_dbc_directories)
  set(_package "dbc_sygnal_${_directory}")
  set(_prefix "${_directory}")

  file(GLOB _dbc_files CONFIGURE_DEPENDS "${_dbc_dir_${_directory}}/*.dbc")
  foreach(_dbc ${_dbc_files})
    dbc_library_name(_lib_name "${_prefix}" "${_dbc}")
    foreach(_extension h hpp)
      file(WRITE "${_compat_header_dir}/${_lib_name}.${_extension}"
        "// Generated compatibility shim -- do not edit.\n"
        "// Prefer including \"${_lib_name}/${_lib_name}.${_extension}\" directly.\n"
        "#pragma once\n"
        "#include \"${_lib_name}/${_lib_name}.${_extension}\"\n")
    endforeach()
    target_link_libraries(${PROJECT_NAME} INTERFACE ${_package}::${_lib_name})
  endforeach()
endforeach()

target_include_directories(${PROJECT_NAME} INTERFACE
  $<BUILD_INTERFACE:${_compat_include_dir}>
  $<INSTALL_INTERFACE:include>
)

install(DIRECTORY ${_compat_header_dir} DESTINATION include)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  dbc_sygnal_cb
  dbc_sygnal_cb_niro_dcan
  dbc_sygnal_hpo
  dbc_sygnal_io
  dbc_sygnal_mcm
  dbc_sygnal_vehicles
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # Decodes the installed DBC directly, so it also covers the database/ install above.
  ament_add_pytest_test(test_mcm_heartbeat_python
    test/test_mcm_heartbeat.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  )

  find_package(Catch2 REQUIRED)

  # Links the sygnal_dbc INTERFACE target and includes sygnal_dbc/mcm_heartbeat.h, i.e.
  # exactly what a pre-split consumer does, so the compatibility layer stays covered.
  add_executable(test_mcm_heartbeat_cpp test/test_mcm_heartbeat.cpp)
  target_link_libraries(test_mcm_heartbeat_cpp PRIVATE Catch2::Catch2WithMain ${PROJECT_NAME})

  # Covers the C++ API and the four-way Control.dbc name collision that PREFIX prevents.
  add_executable(test_generated_cpp_api test/test_generated_cpp_api.cpp)
  target_link_libraries(test_generated_cpp_api PRIVATE
    Catch2::Catch2WithMain
    ${PROJECT_NAME}
    dbc_sygnal_mcm::mcm_heartbeat
    dbc_sygnal_mcm::mcm_control
    dbc_sygnal_io::io_control
    dbc_sygnal_cb::cb_control
    dbc_sygnal_hpo::hpo_control
  )

  foreach(_test test_mcm_heartbeat_cpp test_generated_cpp_api)
    ament_add_test(
      ${_test}
      GENERATE_RESULT_FOR_RETURN_CODE_ZERO
      COMMAND "$<TARGET_FILE:${_test}>"
        -r junit -s
        -o test_results/${PROJECT_NAME}/${_test}_output.xml
      ENV CATCH_CONFIG_CONSOLE_WIDTH=120
      WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
    )
  endforeach()
endif()

ament_package(CONFIG_EXTRAS "sygnal_dbc-extras.cmake")

# Provides the target `beckhoff_plc_ads`: Beckhoff's ADS library
# (https://github.com/Beckhoff/ADS), the same library pyads uses on Linux.
#
# By default it is compiled as a static library from the copy in
# third_party/ADS (see its README), so building needs no internet access.
# Alternatives:
#  - other sources: -DBECKHOFF_PLC_ADS_SOURCE_DIR=/path/to/ADS (a checkout)
#  - an installed upstream library: -DBECKHOFF_PLC_USE_SYSTEM_ADS=ON (find_package(Ads))
#
# The upstream CMakeLists.txt needs CMake >= 3.23 and builds tools and tests,
# so the library sources are compiled here instead.

option(BECKHOFF_PLC_USE_SYSTEM_ADS "Use an installed Beckhoff ADS library (find_package(Ads)) instead of third_party/ADS" OFF)
set(BECKHOFF_PLC_ADS_SOURCE_DIR "${PROJECT_SOURCE_DIR}/third_party/ADS" CACHE PATH
  "Beckhoff ADS sources: third_party/ADS or a checkout of https://github.com/Beckhoff/ADS")

set(BECKHOFF_PLC_ADS_FIND_DEPENDENCY "")

if(BECKHOFF_PLC_USE_SYSTEM_ADS)
  find_package(Ads CONFIG REQUIRED)
  add_library(beckhoff_plc_ads INTERFACE)
  target_link_libraries(beckhoff_plc_ads INTERFACE Ads::AdsLib)
  set(BECKHOFF_PLC_ADS_FIND_DEPENDENCY "find_dependency(Ads)")
  return()
endif()

set(_ads_dir "${BECKHOFF_PLC_ADS_SOURCE_DIR}/AdsLib")
if(NOT EXISTS "${_ads_dir}/standalone/AdsLib.cpp")
  message(FATAL_ERROR "Beckhoff ADS sources not found in ${BECKHOFF_PLC_ADS_SOURCE_DIR} (BECKHOFF_PLC_ADS_SOURCE_DIR)")
endif()

# Standalone (non-TwinCAT router) variant: what is needed for ADS client
# communication over TCP and to add routes.
add_library(beckhoff_plc_ads STATIC
  ${_ads_dir}/AdsDef.cpp
  ${_ads_dir}/AdsLib.cpp
  ${_ads_dir}/Frame.cpp
  ${_ads_dir}/Log.cpp
  ${_ads_dir}/Sockets.cpp
  ${_ads_dir}/standalone/AdsLib.cpp
  ${_ads_dir}/standalone/AmsConnection.cpp
  ${_ads_dir}/standalone/AmsNetId.cpp
  ${_ads_dir}/standalone/AmsPort.cpp
  ${_ads_dir}/standalone/AmsRouter.cpp
  ${_ads_dir}/standalone/NotificationDispatcher.cpp
)
target_include_directories(beckhoff_plc_ads SYSTEM PUBLIC $<BUILD_INTERFACE:${_ads_dir}>)
target_compile_features(beckhoff_plc_ads PUBLIC cxx_std_14)
target_compile_definitions(beckhoff_plc_ads PRIVATE CONFIG_DEFAULT_LOGLEVEL=2)  # warnings: level 1 also reports clean disconnects
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_definitions(beckhoff_plc_ads PRIVATE _GNU_SOURCE)
elseif(MSVC)
  target_compile_definitions(beckhoff_plc_ads PRIVATE NOMINMAX _CRT_SECURE_NO_WARNINGS _CRT_NONSTDC_NO_WARNINGS)
endif()
set_target_properties(beckhoff_plc_ads PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(beckhoff_plc_ads PUBLIC Threads::Threads)
if(WIN32)
  target_link_libraries(beckhoff_plc_ads PUBLIC ws2_32)
endif()

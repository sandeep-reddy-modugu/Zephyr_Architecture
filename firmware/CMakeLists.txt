cmake_minimum_required(VERSION 3.20)

# Which sensors are fitted: a file name in sensors/, or "sim". Example: west build ... -- -DSENSORS=mpu6050_bme280
set(SENSORS iks4a1 CACHE STRING "Sensor set")
if(SENSORS STREQUAL "sim")
  list(APPEND EXTRA_CONF_FILE ${CMAKE_CURRENT_LIST_DIR}/sensors/sim.conf)
else()
  if(NOT EXISTS ${CMAKE_CURRENT_LIST_DIR}/sensors/${SENSORS}.overlay)
    message(FATAL_ERROR "sensors/${SENSORS}.overlay does not exist")
  endif()
  list(APPEND EXTRA_DTC_OVERLAY_FILE ${CMAKE_CURRENT_LIST_DIR}/sensors/${SENSORS}.overlay)
endif()

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(motion_node C)

# 1. Portable application: plain C, no Zephyr headers.
add_library(core STATIC
  core/src/node.c
  core/src/detector.c
  core/src/features.c
  core/src/model.c
  core/src/outbox.c
)
target_include_directories(core PUBLIC core/include)
target_link_libraries(core PRIVATE zephyr_interface)

# 2. Platform: everything that knows Zephyr.
target_sources(app PRIVATE
  platform/zephyr/main.c
  platform/zephyr/link_mqtt.c
  platform/zephyr/settings.c
  platform/zephyr/health.c
)
if(CONFIG_NODE_SIM_SENSORS)
  target_sources(app PRIVATE platform/zephyr/sensors_sim.c)
else()
  target_sources(app PRIVATE platform/zephyr/sensors_zephyr.c)
endif()
target_include_directories(app PRIVATE platform/zephyr)
target_link_libraries(app PRIVATE core)

cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(zephyr_uwb)

set(DW1000_ROLE "tag" CACHE STRING "DW1000 role: tag or anchor")
set_property(CACHE DW1000_ROLE PROPERTY STRINGS tag anchor)

if(DW1000_ROLE STREQUAL "tag")
  target_compile_definitions(app PRIVATE TAG_MODE=1 ANCHOR_MODE=0)
elseif(DW1000_ROLE STREQUAL "anchor")
  target_compile_definitions(app PRIVATE TAG_MODE=0 ANCHOR_MODE=1)
else()
  message(FATAL_ERROR "Unsupported DW1000_ROLE='${DW1000_ROLE}', use 'tag' or 'anchor'")
endif()

target_include_directories(app PRIVATE ${ZEPHYR_BASE}/drivers/ieee802154)
target_sources(app PRIVATE src/main.cpp)

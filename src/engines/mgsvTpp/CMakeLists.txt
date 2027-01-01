# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 gfgerard and the Gyro4All contributors
# Additional permissions under GNU GPL version 3 section 7: see COPYING.md

# Metal Gear Solid V: The Phantom Pain (Fox Engine) module: the player camera's look angles, hooked at their update.
add_library(gyro_mgsv_tpp OBJECT mgsv_tpp_engine.cpp)
target_include_directories(gyro_mgsv_tpp PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(gyro_mgsv_tpp PRIVATE gyro_options gyro_core)

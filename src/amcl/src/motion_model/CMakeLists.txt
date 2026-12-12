# File:        CMakeLists.txt
# Description: Build and install the differential and omnidirectional motion plugins.
#
# Author:      litianshun
# Email:       litianshun.cn@gmail.com
# Copyright:   Copyright (c) 2026 litianshun
#
# All rights reserved.
#
# The attribution above covers local changes only.

add_library(dj_amcl_motions SHARED
  omni_motion_model.cpp
  differential_motion_model.cpp
)
target_link_libraries(dj_amcl_motions dj_amcl_pf)
ament_target_dependencies(dj_amcl_motions
  pluginlib
  nav2_util
)

install(TARGETS
  dj_amcl_motions
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

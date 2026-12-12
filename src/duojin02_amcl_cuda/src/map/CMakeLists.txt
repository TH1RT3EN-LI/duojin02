# File:        CMakeLists.txt
# Description: Build and install the occupancy map and distance field library.
#
# Author:      litianshun
# Email:       litianshun.cn@gmail.com
# Copyright:   Copyright (c) 2026 litianshun
#
# All rights reserved.
#
# The attribution above covers local changes only.

add_library(duojin02_amcl_map_lib SHARED
  map.c
  map_range.c
  map_cspace.cpp
)

install(TARGETS
  duojin02_amcl_map_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

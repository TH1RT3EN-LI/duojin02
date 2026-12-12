# File:        CMakeLists.txt
# Description: Build the laser sensor models and the selected observation backend.
#
# Author:      litianshun
# Email:       litianshun.cn@gmail.com
# Copyright:   Copyright (c) 2026 litianshun
#
# All rights reserved.
#
# The attribution above covers local changes only.

add_library(dj_amcl_sensors SHARED
  laser/laser.cpp
  laser/beam_model.cpp
  laser/likelihood_field_model.cpp
  laser/likelihood_field_model_prob.cpp
)
target_link_libraries(dj_amcl_sensors dj_amcl_pf dj_amcl_map)

install(TARGETS
  dj_amcl_sensors
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
target_sources(dj_amcl_sensors PRIVATE laser/observation_backend.cpp)
if(DUOJIN_ENABLE_CUDA)
  target_sources(dj_amcl_sensors PRIVATE laser/observation_cuda.cu)
  target_compile_definitions(dj_amcl_sensors PRIVATE DJ_AMCL_HAS_CUDA)
  target_link_libraries(dj_amcl_sensors CUDA::cudart_static)
  set_target_properties(dj_amcl_sensors PROPERTIES CUDA_RUNTIME_LIBRARY Static CUDA_STANDARD 17
    CUDA_ARCHITECTURES "${CMAKE_CUDA_ARCHITECTURES}")
  target_compile_options(dj_amcl_sensors PRIVATE $<$<COMPILE_LANGUAGE:CUDA>:--fmad=false>)
endif()

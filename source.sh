#!/usr/bin/env bash
# File:        source.sh
# Description: Load the ROS runtime and select the active robot workspace.
#
# Author:      litianshun
# Email:       litianshun.cn@gmail.com
# Copyright:   Copyright (c) 2026 litianshun
#
# All rights reserved.

duojin02_source_environment() {
  local environment_root
  environment_root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)" || return $?
  source "$environment_root/scripts/environment.sh" || return $?
  if [[ "$environment_root" == /opt/duojin02 && -d /ws ]]; then
    environment_root=/ws
  fi
  duojin02_setup_environment runtime "$environment_root"
}

duojin02_source_environment

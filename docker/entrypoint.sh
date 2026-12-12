#!/usr/bin/env bash
# File:        entrypoint.sh
# Description: Load the robot runtime environment and execute the container command.
#
# Author:      litianshun
# Email:       litianshun.cn@gmail.com
# Copyright:   Copyright (c) 2026 litianshun
#
# All rights reserved.

set -e
source /opt/duojin02/source.sh
exec "$@"

#!/usr/bin/env bash
# File:        stop.sh
# Description: Stop and remove the selected development container.
#
# Author:      litianshun
# Email:       litianshun.cn@gmail.com
# Copyright:   Copyright (c) 2026 litianshun
#
# All rights reserved.

set -euo pipefail
NAME="${NAME:-duojin02_hardware}"
docker rm -f "$NAME" 2>/dev/null || true
echo "Stopped & removed: $NAME"

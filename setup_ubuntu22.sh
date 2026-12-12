#!/usr/bin/env bash
# File:        setup_ubuntu22.sh
# Description: Install the hardware workspace dependencies on Ubuntu 22.04.
#
# Author:      litianshun
# Email:       litianshun.cn@gmail.com
# Copyright:   Copyright (c) 2026 litianshun
#
# All rights reserved.

set -eo pipefail
hardware_root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
"$hardware_root/scripts/setup/install_dependencies.sh"
echo "Dependencies installed. Run ./scripts/build/build_hardware.sh and source ./source.sh."

#!/usr/bin/env bash

###############################################################################
# Copyright 2017 The jmc_auto Authors. All Rights Reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
###############################################################################


DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"

source "${DIR}/jmc_auto_base.sh"

if [ ! -d "${JMC_AUTO_ROOT_DIR}/data/bag" ]; then
    mkdir -p "${JMC_AUTO_ROOT_DIR}/data/bag"
fi

cd "${JMC_AUTO_ROOT_DIR}/data/bag"

function start() {
    LOG="/tmp/jmc_auto_record.out"
    NUM_PROCESSES="$(pgrep -c -f "rosbag record")"
    if [ "${NUM_PROCESSES}" -eq 0 ]; then
        nohup rosbag record -b 2048  \
            /jmc_auto/sensor/gnss/bestgnsspos \
            /jmc_auto/sensor/gnss/odometry \
            /jmc_auto/planning \
            /jmc_auto/control \
            /jmc_auto/control/pad \
            /jmc_auto/localization/pose \
            /jmc_auto/canbus/chassis \
            /jmc_auto/monitor </dev/null >"${LOG}" 2>&1 &
    fi
}

function stop() {
    pkill -SIGINT -f rosbag
}

case $1 in
  start)
    start
    ;;
  stop)
    stop
    ;;
  *)
    start
    ;;
esac

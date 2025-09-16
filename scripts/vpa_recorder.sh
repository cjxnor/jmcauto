#!/bin/bash
#####################################################
# File Name: vpa_recorder.sh
# Author: Leo
# mail: yli97@jmc.com.cn
# Created Time: Friday, September 16, 2022 PM03:22:03 HKT
#####################################################


DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"

cd "${DIR}/.."

source "${DIR}/jmc_auto_base.sh"

function start() {
    LOG="${JMC_AUTO_ROOT_DIR}/data/log/vpa_recorder.out"
    CMD="python modules/tools/AVP_map/map_recorder.py"
    NUM_PROCESSES="$(pgrep -c -f "AVP_map/map_recorder")"
    if [ "${NUM_PROCESSES}" -eq 0 ]; then
        eval "nohup ${CMD} </dev/null >${LOG} 2>&1 &"
    fi
}

function stop() {
    pkill -u $DOCKER_USER_ID -SIGKILL -f "AVP_map/map_recorder"
    if [ $? -eq 0 ]; then
        python modules/tools/AVP_map/map_gen_single_lane.py \
                            modules/map/data/avp_test/garage.csv \
                            modules/map/data/avp_test/base_map.txt \
                            10
        bash scripts/generate_avp_map.sh avp_test
        supervisorctl restart dreamview
    fi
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

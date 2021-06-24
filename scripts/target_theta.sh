#name: target_theta.sh
# Author: Leo
# mail: yli97@jmc.com.cn
# Created Time: 二  6/22 13:49:58 2021
#####################################################

#!/bin/bash

grep -E 'target_theta' $1 >> target_theta.csv
cat target_theta.csv |awk '{print $7}' >> target_theta1.csv
mv target_theta1.csv target_theta.csv
sed '/^[  ]*$/d' target_theta.csv

grep -E -w 'lat_controller.cc:587' $1 >> heading_error.csv
cat heading_error.csv |awk '{print $6}' >> heading_error1.csv
mv heading_error1.csv heading_error.csv
sed '/^[  ]*$/d' heading_error.csv
sed '/heading_error/d' heading_error.csv


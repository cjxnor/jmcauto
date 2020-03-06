## ultrasonic_radar
该驱动基于ROS开发，支持ultrasonic ARS。

### 运行
该驱动需要在jmc_auto docker环境中运行。
```bash
# in docker
cd /jmc_auto
source scripts/jmc_auto_base.sh
# 启动
./scripts/ultrasonic_radar.sh start
# 停止
./scripts/ultrasonic_radar.sh stop
```

### Topic
**topic name**: /jmc_auto/sensor/ultrasonic_radar
**data type**:  jmc_auto::drivers::Ultrasonic
**channel ID**: CHANNEL_ID_THREE
**proto file**: [modules/drivers/proto/ultrasonic_radar.proto](https://github.com/JmcAutoAuto/jmc_auto/blob/master/modules/drivers/proto/ultrasonic_radar.proto)

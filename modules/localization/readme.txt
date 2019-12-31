起动：
nohup bazel-bin/modules/localization/localization_nodelet --flagfile=modules/localization/conf/rtk_adapter.conf --log_dir=data/log </dev/null >data/log/localization.out 2>&1 &
关闭
kill 进程号

GNSS：

MKDIR －P  WC／SRC
CD  WC／SRC
CATKIN—CREATE——PKG  GNSS ROSCPP ROSPY STD－MSGS

1021  nohup bazel-bin/modules/localization/localization_nodelet --flagfile=modules/localization/conf/rtk_adapter.conf --log_dir=data/log </dev/null >data/log/localization.out 2>&1 &
 1022  cd data/log/
 1023  ls
 1024  tail -f localization.out 
 1025  ls
 1026  cd ../..
 1027* 
 1028  ps -ef |grep locali*
 
 1030  cd
 1031  mkdir －p zlp／src
 1032  cd zlp／src
 1033  catkin_create_pkg  gnss roscpp std_msgs rospy
 1034  ll
 1035  cd gnss
 1036  ll
 1037  cd ../
 1038  rm -r gnss
 1039  cp -r ~/jmc_master/modules/drivers/gnss ./
 1040  ll
 1041  cd ../
 
 1045  cd zlp
 1046  ls
 1047  catkin_make
 1048  cd src
 1049  ll
 1050  cd gnss
 1051  ll
 1052  cd ../
 1053  ll
 1054  source devel/setup.bash
 1055  roslaunch gnss jmc_gnss_driver.launch 
 1056  cd src/gnss/launch/
 1057  vim jmc_gnss_driver.launch 
 1058  roslaunch gnss jmc_gnss_driver.launch 


/******************************************************************************
 * Copyright 2018 The jmc_auto Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/

/**
 * @file lidar_msg_transfer.h
 * @brief The class of LidarMagTransfer
 */

#ifndef MODULES_LOCALIZATION_MSF_LIDAR_MSG_TRANSFER_H_
#define MODULES_LOCALIZATION_MSF_LIDAR_MSG_TRANSFER_H_

#include <cstdint>

#include "sensor_msgs/PointCloud2.h"
#include "modules/localization/msf/local_integ/localization_lidar.h"

/**
 * @namespace jmc_auto::localization::msf
 * @brief jmc_auto::localization::msf
 */
namespace jmc_auto {
namespace localization {
namespace msf {

using namespace apollo::localization::msf;
class LidarMsgTransfer {
 public:
  LidarMsgTransfer();

  static void Transfer(
      const sensor_msgs::PointCloud2 &message, LidarFrame *lidar_frame);
  void TransferCloud(
      const sensor_msgs::PointCloud2 &message, LidarFrame *lidar_frame);

 protected:
  void ParseCloudField(const sensor_msgs::PointCloud2 &message);
  void TransferOrganizedCloud32(
      const sensor_msgs::PointCloud2 &message, LidarFrame *lidar_frame);
  void TransferOrganizedCloud64(
      const sensor_msgs::PointCloud2 &message, LidarFrame *lidar_frame);
  void TransferUnorganizedCloud32(
      const sensor_msgs::PointCloud2 &message, LidarFrame *lidar_frame);
  void TransferUnorganizedCloud64(
      const sensor_msgs::PointCloud2 &message, LidarFrame *lidar_frame);

 protected:
  uint32_t width_;  //用点的数量表示点云数据集的宽度,r如果它能确定有序点云数据集的宽度（一行中点的数目），例如：WIDTH 640  表示每行有640个点
  uint32_t height_;  //用点的数目表示点云数据集的高度。类似于WIDTH.表示有序点云数据集的高度（行的总数），例如：WIDTH 640  #像图像一样的有序结构，有640行和480列，HEIGHT 480  # 这样该数据集中共有640*480=307200个点
  uint32_t x_offset_;  //点云数据中X方向偏移量
  uint32_t y_offset_;  //点云数据中y方向偏移量
  uint32_t z_offset_;  //点云数据中z方向偏移量
  uint32_t t_offset_;  //点云数据中time偏移量
  uint32_t i_offset_;  //点云数据中intensity(强度)的偏移量
  uint8_t x_datatype_;
  uint8_t y_datatype_;  //datatype表示存储点云数据的数据类型
  uint8_t z_datatype_;
  uint32_t x_count_;   //count表示每一个维度包含的元素数目
  uint32_t y_count_;
  uint32_t z_count_;
};

}  // namespace msf
}  // namespace localization
}  // namespace jmc_auto

#endif  // MODULES_LOCALIZATION_MSF_GNSS_MSG_TRANSFER_H_

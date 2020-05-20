/******************************************************************************
 * Copyright 2017 The jmc_auto Authors. All Rights Reserved.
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

#include <boost/filesystem.hpp>
#include <boost/program_options.hpp>
#include "modules/localization/msf/local_tool/map_creation/poses_interpolation/poses_interpolation.h"

int main(int argc, char **argv) {
  boost::program_options::options_description boost_desc("Allowed options"); //选项描述器
  boost_desc.add_options()("help", "produce help message")(
      "input_poses_path", boost::program_options::value<std::string>(),
      "provide input poses path")("ref_timestamps_path",
                                  boost::program_options::value<std::string>(),
                                  "provide reference timestamp path")(
      "extrinsic_path", boost::program_options::value<std::string>(),
      "provide velodyne extrinsic path")(
      "output_poses_path", boost::program_options::value<std::string>(),
      "provide output poses path");

  boost::program_options::variables_map boost_args;  //选项存储器，用于储存解析后的选项
  boost::program_options::store(
      boost::program_options::parse_command_line(argc, argv, boost_desc),
      boost_args);  //将通过命令参数传递解析后，存储到容器中
  boost::program_options::notify(boost_args); //通知variables_map去更新所有的外部变量

  if (boost_args.count("help") || !boost_args.count("input_poses_path") ||
      !boost_args.count("ref_timestamps_path") ||
      !boost_args.count("extrinsic_path") ||
      !boost_args.count("output_poses_path")) {
    std::cout << boost_desc << std::endl;  //count()->检测某个选项是否被输入
    return 0;
  }

  std::string input_poses_path =
      boost_args["input_poses_path"].as<std::string>();
  std::string ref_timestamps_path =
      boost_args["ref_timestamps_path"].as<std::string>();
  std::string extrinsic_path = boost_args["extrinsic_path"].as<std::string>();
  std::string out_poses_path =
      boost_args["output_poses_path"].as<std::string>();

  jmc_auto::localization::msf::PosesInterpolation pose_interpolation;
  bool success = pose_interpolation.Init(input_poses_path, ref_timestamps_path,
                                         out_poses_path, extrinsic_path);   //加载激光雷达的外参数，放进extrinsic_path中

  if (success) {
    pose_interpolation.DoInterpolation();
  }

  return 0;
}

/******************************************************************************
 * Copyright 2018 The JmcAuto Authors. All Rights Reserved.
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

#ifndef MODULES_PERCEPTION_OBSTACLE_CAMERA_DETECTOR_JMC_CAFFE_DETECTOR_H_
#define MODULES_PERCEPTION_OBSTACLE_CAMERA_DETECTOR_JMC_CAFFE_DETECTOR_H_

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

#include "caffe/caffe.hpp"

#include "modules/perception/obstacle/camera/detector/yolo_camera_detector/proto/yolo.pb.h"
#include "modules/perception/proto/yolo_camera_detector_config.pb.h"

#include "modules/perception/cuda_util/network.h"
#include "modules/perception/cuda_util/region_output.h"
#include "modules/perception/cuda_util/util.h"
#include "modules/perception/obstacle/base/types.h"
#include "modules/perception/obstacle/camera/common/cnn_adapter.h"
#include "modules/perception/obstacle/camera/detector/common/feature_extractor.h"
#include "modules/perception/obstacle/camera/dummy/dummy_algorithms.h"
#include "modules/perception/obstacle/camera/interface/base_camera_detector.h"

namespace jmc_auto {
namespace perception {

struct Boundingbox{
    float xmin;
    float ymin;
    float xmax;
    float ymax;
    float score;
    int cid;
};

struct Anchor{
    float width;
    float height;
};

class JmcCaffeDetector : public BaseCameraDetector {
  public:
  JmcCaffeDetector() : BaseCameraDetector() 
  {
    data_ = new float[3 * input_width_ * input_height_];
  }

  virtual ~JmcCaffeDetector() 
  {
    if(data_)
    {
      delete[] data_;
    }
  }

  bool Init(const CameraDetectorInitOptions &options =
                CameraDetectorInitOptions()) override;

  bool Detect(const cv::Mat &frame, const CameraDetectorOptions &options,
              std::vector<std::shared_ptr<VisualObject>> *objects) override;

  bool Multitask(const cv::Mat &frame, const CameraDetectorOptions &options,
                std::vector<std::shared_ptr<VisualObject>> *objects,
                cv::Mat *mask);

  bool Lanetask(const cv::Mat &frame, cv::Mat *mask);

  bool Extract(std::vector<std::shared_ptr<VisualObject>> *objects) {
    for (auto &extractor : extractors_) {
      extractor->extract(objects);
    }
    return true;
  }

  std::string Name() const override;

  protected:

  template <typename T>
  T clip(const T &n, const T &lower, const T &upper)
  {
      return std::max(lower, std::min(n, upper));
  }

  template<class ForwardIterator>
  inline size_t argmax(ForwardIterator first, ForwardIterator last)
  {
      return std::distance(first, std::max_element(first, last));
  }

  template <typename T>
  T sigmoid(const T &n) {
      return 1 / (1 + exp(-n));
  }

  std::vector<Anchor> initAnchors();

  void transform(const int &ih, const int &iw, const int &oh, const int &ow, std::vector<Boundingbox> &bboxes,
                bool is_padding);

  cv::Mat renderBoundingBox(cv::Mat image, const std::vector<Boundingbox> &bboxes);

  void nms_cpu(std::vector<Boundingbox> &bboxes, float threshold);

  void postProcessParall(const int height, const int width, int scale_idx, float postThres, 
                float * origin_output, std::vector<int> Strides, std::vector<Anchor> Anchors, std::vector<Boundingbox> *bboxes);

  std::vector<Boundingbox> postProcess(std::vector<float *> origin_output, float postThres, float nmsThres);

  cv::Mat preprocess_img(const cv::Mat& img);

  bool cvtToVisualObject(std::vector<Boundingbox> bboxes,std::vector<std::shared_ptr<VisualObject>> *objects);

  ObjectType cvtToJmcobj(int cid);

  private:
  //std::shared_ptr<CNNAdapter> cnnadapter_;
  //std::shared_ptr<CNNAdapter> cnnadapter_lane_;
  boost::shared_ptr<caffe::Net<float>> net_;

  caffe::Blob<float> *input_layer_{nullptr};

  float *data_{nullptr};

  //std::shared_ptr<VisualObject> obj(new VisualObject);

  std::vector<boost::shared_ptr<BaseFeatureExtractor>> extractors_;
  int input_width_{640};
  int input_height_{640};
  bool is_padding_{true};
  int num_class_{80};
  float nms_thresh_{0.6};
  float conf_thresh_{0.3};
  //int jmc_num_classes_{ObjectType::}
};

REGISTER_CAMERA_DETECTOR(JmcCaffeDetector);

}  // namespace perception
}  // namespace jmc_auto
#endif  // MODULES_PERCEPTION_OBSTACLE_CAMERA_DETECTOR_JMC_CAFFE_DETECTOR_H_

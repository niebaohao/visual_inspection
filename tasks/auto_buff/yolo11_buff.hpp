#ifndef AUTO_BUFF__YOLO11_BUFF_HPP
#define AUTO_BUFF__YOLO11_BUFF_HPP

#include <NvInfer.h>
#include <cuda_runtime_api.h>
#include <yaml-cpp/yaml.h>

#include <filesystem>
#include <memory>
#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

#include "tools/logger.hpp"

namespace auto_buff
{
const std::vector<std::string> class_names = {"buff", "r"};

class Logger : public nvinfer1::ILogger
{
public:
  void log(Severity severity, const char * msg) noexcept override;
};

class YOLO11_BUFF
{
public:
  struct Object
  {
    cv::Rect_<float> rect;
    int label;
    float prob;
    std::vector<cv::Point2f> kpt;
  };

  YOLO11_BUFF(const std::string & config);
  ~YOLO11_BUFF();

  // 使用NMS，用来获取多个框
  std::vector<Object> get_multicandidateboxes(cv::Mat & image);

  // 寻找置信度最高的框
  std::vector<Object> get_onecandidatebox(cv::Mat & image);

private:
  void load_engine(const std::string & engine_path);
  void build_engine(const std::string & onnx_path, const std::string & engine_path);

  // TensorRT related
  Logger logger_;
  std::unique_ptr<nvinfer1::IRuntime> runtime_;
  std::unique_ptr<nvinfer1::ICudaEngine> engine_;
  std::unique_ptr<nvinfer1::IExecutionContext> context_;
  cudaStream_t stream_;

  std::vector<void *> buffers_;
  nvinfer1::DataType input_dtype_;
  nvinfer1::DataType output_dtype_;
  size_t input_bytes_;
  size_t output_bytes_;
  int input_index_;
  int output_index_;
  size_t input_size_;
  size_t output_size_;

  float * host_output_buffer_ = nullptr;

  const int NUM_POINTS = 6;

  // 将image保存为"../result/$${programName}.jpg"
  void save(const std::string & programName, const cv::Mat & image);
  
  size_t get_dtype_size(nvinfer1::DataType type) const;
};
}  // namespace auto_buff
#endif

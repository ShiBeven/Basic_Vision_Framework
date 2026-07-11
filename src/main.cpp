#include <opencv2/opencv.hpp>

#include "io/camera.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/yaml.hpp"

const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{@config-path   | configs/camera.yaml | yaml配置文件路径}";

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto config_path = cli.get<std::string>("@config-path");

  tools::Exiter exiter;
  io::Camera camera(config_path);

  cv::Mat img;
  std::chrono::steady_clock::time_point t;

  while (!exiter.exit()) {
    camera.read(img, t);

    // ---- 在此处插入你的视觉处理逻辑 ----

    // 示例：显示图像
    // cv::imshow("frame", img);
    // if (cv::waitKey(1) == 'q') break;
  }

  return 0;
}

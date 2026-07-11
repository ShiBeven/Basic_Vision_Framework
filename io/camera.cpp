#include "camera.hpp"

#include <stdexcept>

#ifdef SP_VISION_HAS_HIKROBOT
#include "hikrobot/hikrobot.hpp"
#endif
#include "usbcamera/usbcamera.hpp"
#include "tools/yaml.hpp"

namespace io
{
Camera::Camera(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto camera_name = tools::read<std::string>(yaml, "camera_name");
  auto exposure_ms = tools::read<double>(yaml, "exposure_ms");

  if (camera_name == "hikrobot") {
#ifdef SP_VISION_HAS_HIKROBOT
    auto gain = tools::read<double>(yaml, "gain");
    auto vid_pid = tools::read<std::string>(yaml, "vid_pid");
    camera_ = std::make_unique<HikRobot>(exposure_ms, gain, vid_pid);
#else
    throw std::runtime_error(
      "camera_name is \"hikrobot\" but HikRobot SDK support was not compiled in. "
      "Install the MVS SDK and set HIKROBOT_SDK_ROOT, then rebuild.");
#endif
  }

  else if (camera_name == "usbcamera") {
    auto open_name = tools::read<std::string>(yaml, "open_name");
    camera_ = std::make_unique<USBCamera>(open_name, config_path);
  }

  else {
    throw std::runtime_error("Unknown camera_name: " + camera_name + "!");
  }
}

void Camera::read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
{
  camera_->read(img, timestamp);
}

void Camera::set_exposure(double exposure_ms)
{
  camera_->set_exposure(exposure_ms);
}

void Camera::set_gain(double gain)
{
  camera_->set_gain(gain);
}

double Camera::camera_fps() const
{
  return camera_->camera_fps();
}

}  // namespace io

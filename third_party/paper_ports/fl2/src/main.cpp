#include "LIVMapper.h"

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  // LIVMapper 内部会自建名为 "laserMapping" 的节点并接管全部 IO，
  // 这里的 node 只用于构造 ImageTransport 入参，必须给真实实例（不能是空指针）。
  auto nh = std::make_shared<rclcpp::Node>("laserMapping_aux");
  {
    image_transport::ImageTransport it_(nh);
    LIVMapper mapper(nh, "laserMapping");
    mapper.initializeSubscribersAndPublishers(nh, it_);
    mapper.run(nh);
    // Destroy publishers, timers, worker callbacks and CSV guards before the
    // explicit shutdown below.  SIGINT can still invalidate the context while
    // run() is finishing a frame; publishing guards handle that separate race.
  }
  rclcpp::shutdown();
  nh.reset();
  return 0;
}

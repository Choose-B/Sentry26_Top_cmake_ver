#include "robot_check.hpp"

#include "robot_config.hpp"


Online vision_online(VISION_TIMEOUT_MS);
Online lidar_online(LIDAR_TIMEOUT_MS);


RobotCheck robot_check_update(const DeviceEt08 &et08, const Et08Data &rc)
{
  RobotCheck c;
  c.receiver  = et08.receiver_online();
  c.rc_online = c.receiver && (rc.sA == 1) && (rc.ch2 != 1);
  c.vision    = (vision_online.isOnline() == Status::OK);
  c.lidar     = (lidar_online.isOnline() == Status::OK);
  return c;
}

#include <ros/ros.h>
#include <tf/transform_listener.h>
#include <tf/transform_broadcaster.h>
// tf chage https://zhuanlan.zhihu.com/p/340016739


int main(int argc, char** argv){
  ros::init(argc, argv, "Trans_TF_2d");

  ros::NodeHandle node;

  tf::TransformListener listener;
  tf::TransformBroadcaster broadcaster;
  tf::Transform transform_broadcaster;
  ros::Duration(1.0).sleep();

  ros::Rate rate(1000);
  while (node.ok()){
    tf::StampedTransform transform_listener;
    
    try{
      listener.lookupTransform("map", "body",  
                               ros::Time(0), transform_listener);
    }
    catch (tf::TransformException &ex){
      ROS_ERROR("%s",ex.what());
      ros::Duration(1.0).sleep();
      continue; // 查询 TF 失败时跳过发布，避免发送未初始化的非法变换
    }
    double robot_pose_x = transform_listener.getOrigin().x();
    double robot_pose_y = transform_listener.getOrigin().y();

    // 从旋转矩阵精确提取纯偏航角 yaw 并重建单位四元数，
    // 修复原代码直接截断 tf::Quaternion(0, 0, z, w) 未归一化导致的航向误差或 TF 告警
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    tf::Matrix3x3(transform_listener.getRotation()).getRPY(roll, pitch, yaw);
    tf::Quaternion yaw_quat = tf::createQuaternionFromYaw(yaw);

    transform_broadcaster.setOrigin( tf::Vector3(robot_pose_x, robot_pose_y, 0.0) );
    transform_broadcaster.setRotation( yaw_quat );
    broadcaster.sendTransform(tf::StampedTransform(transform_broadcaster, ros::Time::now(), "map", "body_2d"));
    

    rate.sleep();
  }
  return 0;
};
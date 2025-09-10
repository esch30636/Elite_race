#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PoseStamped.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>

ros::Publisher pub;
ros::Publisher odom_ego_pub;
ros::Publisher pose_ego_pub;

// 高度限制函数
double limitHeight(double z) {
    z = 0.8;
    return z;
}

// 里程计回调函数
void odomCallback(const nav_msgs::OdometryConstPtr& msg) {
    nav_msgs::Odometry output_odom = *msg;
    
    double original_z = msg->pose.pose.position.z;
    double limited_z = limitHeight(original_z);
    
    // 限制高度
    output_odom.pose.pose.position.z = limited_z;
    
    // 如果高度被修改，打印信息
    if (abs(original_z - limited_z) > 0.001) {
        ROS_INFO_THROTTLE(1.0, "Odom height limited: %.3f -> %.3f", original_z, limited_z);
    }
    
    // 发布修改后的里程计数据
    odom_ego_pub.publish(output_odom);
}

// 位姿回调函数  
void poseCallback(const geometry_msgs::PoseStampedConstPtr& msg) {
    geometry_msgs::PoseStamped output_pose = *msg;
    
    double original_z = msg->pose.position.z;
    double limited_z = limitHeight(original_z);
    
    // 限制高度
    output_pose.pose.position.z = limited_z;
    
    // 如果高度被修改，打印信息
    if (abs(original_z - limited_z) > 0.001) {
        ROS_INFO_THROTTLE(1.0, "Pose height limited: %.3f -> %.3f", original_z, limited_z);
    }
    
    // 发布修改后的位姿数据
    pose_ego_pub.publish(output_pose);
}

void pointCloudCallback(const sensor_msgs::PointCloud2ConstPtr &input)
{
  static tf2_ros::Buffer tf_buffer;
  static tf2_ros::TransformListener tf_listener(tf_buffer);

  geometry_msgs::TransformStamped transform_stamped;
  try
  {
    // 获取从 lidar_link 到 world 的变换
    transform_stamped = tf_buffer.lookupTransform("world", "camera_init", ros::Time(0));
  }
  catch (tf2::TransformException &ex)
  {
    ROS_WARN("%s", ex.what());
    return;
  }

  // 创建一个用于存储转换后点云数据的对象
  sensor_msgs::PointCloud2 output;

  // 使用 tf2 将点云数据转换到 world 坐标系
  tf2::doTransform(*input, output, transform_stamped);

  // 设置输出点云的坐标系
  output.header.frame_id = "world";

  // 发布转换后的点云
  pub.publish(output);
}

int main(int argc, char **argv)
{
  ros::init(argc, argv, "pointcloud_transformer");
  ros::NodeHandle nh;

  // 订阅激光雷达的点云数据
  // ros::Subscriber sub = nh.subscribe("/cloud_registered", 10, pointCloudCallback);
  
  ros::Subscriber sub = nh.subscribe("/map_accumulator/accumulated_map", 10, pointCloudCallback);

  // 创建发布器，用于发布转换后的点云数据
  pub = nh.advertise<sensor_msgs::PointCloud2>("/cloud_registered_world", 10);

  // *** 新增：订阅mavros位置话题 ***
  ros::Subscriber odom_sub = nh.subscribe("/mavros/local_position/odom", 10, odomCallback);
  ros::Subscriber pose_sub = nh.subscribe("/mavros/local_position/pose", 10, poseCallback);

  // *** 新增：创建ego位置话题发布器 ***
  odom_ego_pub = nh.advertise<nav_msgs::Odometry>("/mavros/local_position/odom/ego", 10);
  pose_ego_pub = nh.advertise<geometry_msgs::PoseStamped>("/mavros/local_position/pose/ego", 10);

  ros::Rate r(100.0);

  while (ros::ok())
  {
    // 调用一次回调函数
    ros::spinOnce();
    r.sleep();
  }

  return 0;
}

#ifndef LOCAL_PLANNER_H
#define LOCAL_PLANNER_H

#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <geometry_msgs/TwistStamped.h>
#include <sensor_msgs/PointCloud2.h>  // 点云消息
#include <pcl/point_cloud.h>         // PCL点云
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <apoc_pkg/local_planner_cmd.h>

#include <vector>
#include <cmath>
#include <Eigen/Dense>  // 矩阵运算

// VFH算法核心参数配置
struct VFHParams {
    int sector_count = 36;          // 极坐标扇区数量（36个扇区对应10°/扇区）
    float max_sensor_range = 5.0f;  // 传感器最大探测距离(m)
    float min_sensor_range = 0.2f;  // 传感器最小探测距离(m)
    float safety_radius = 0.5f;     // 避障安全半径(m)
    float histogram_threshold = 30.0f;  // 障碍物直方图阈值（用于区分安全/危险扇区）
    float goal_direction_weight = 0.8f; // 目标方向权重（影响方向选择）
    float smoothing_factor = 0.2f;   // 方向平滑因子
    float waypoint_distance = 0.3f;  // 航点间距(m)
};

// 极坐标扇区结构（VFH核心数据结构）
struct PolarSector {
    int index;                      // 扇区索引（0~sector_count-1）
    float angle_min;                // 扇区最小角度(rad)
    float angle_max;                // 扇区最大角度(rad)
    float obstacle_density;         // 障碍物密度（0~100）
    bool is_safe;                   // 是否为安全扇区
};

class LocalPlanner {
private:
    // ROS核心组件
    ros::NodeHandle nh;
    ros::Rate rate;
    ros::Time last_request;

    // 订阅器
    ros::Subscriber local_pos_sub;      // 本地位置订阅
    ros::Subscriber planner_cmd_sub;    // 规划指令订阅
    ros::Subscriber point_cloud_sub;    // 点云数据订阅

    // 发布器
    ros::Publisher planner_path_pub;    // 规划路径发布
    ros::Publisher target_vel_pub;      // 目标速度发布
    ros::Publisher vfh_histogram_pub;   // VFH直方图可视化发布

    // 状态与位置信息
    mavros_msgs::State current_state;
    geometry_msgs::PoseStamped current_pose;  // 当前位置
    apoc_pkg::local_planner_cmd goal_cmd;     // 目标点指令
    bool has_goal = false;                    // 是否有有效目标

    // VFH算法核心数据
    VFHParams vfh_params;                     // VFH参数
    std::vector<PolarSector> polar_sectors;   // 极坐标扇区数组
    pcl::PointCloud<pcl::PointXYZ> obstacle_cloud;  // 障碍物点云

    // 路径与航点
    std::vector<geometry_msgs::PoseStamped> planned_path;  // 规划路径
    geometry_msgs::TwistStamped target_vel;                // 目标速度指令

    // 内部计算函数
    float calculateYawFromQuaternion(const geometry_msgs::Quaternion& quat);
    Eigen::Vector2f getGoalDirectionVector();
    int findSectorIndex(float angle_rad);
    float angleDifference(float a, float b);  // 计算角度差（带符号）

    // 回调函数
    void local_pos_cb(const geometry_msgs::PoseStamped::ConstPtr& msg);
    void planner_cmd_cb(const apoc_pkg::local_planner_cmd::ConstPtr& msg);
    void point_cloud_cb(const sensor_msgs::PointCloud2::ConstPtr& msg);

public:
    LocalPlanner(ros::NodeHandle& node, double loop_rate = 20.0);  // 构造函数

    // VFH核心流程
    void buildPolarHistogram();              // 构建极坐标障碍物直方图
    int selectBestDirection();               // 选择最优行驶方向
    void generateWaypoint();                 // 生成下一步航点
    void computeVelocityCommand();           // 计算速度指令

    // 主循环函数
    void run();                              // 规划器主运行函数

    // 参数配置函数
    void loadParams();                       // 从ROS参数服务器加载参数
};

#endif  // LOCAL_PLANNER_H

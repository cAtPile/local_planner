#ifndef LOCAL_PLANNER_H
#define LOCAL_PLANNER_H

#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <pcl_ros/point_cloud.h>
#include <pcl/point_types.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>

#include <apoc_pkg/local_planner_cmd.h>
#include <nav_msgs/Path.h>

#include <vector>
#include <cmath>
#include <deque>

// 点云类型定义
typedef pcl::PointCloud<pcl::PointXYZ> PointCloud;

// 路径节点结构
struct PathNode {
    Eigen::Vector3f position;  // 位置(x,y,z)
    float cost;                // 节点代价
    int parent_idx;            // 父节点索引
    PathNode(Eigen::Vector3f pos, float c, int idx) 
        : position(pos), cost(c), parent_idx(idx) {}
};

// 极坐标直方图结构（用于障碍物表示）
struct PolarHistogram {
    std::vector<float> distances;  // 每个角度方向的障碍物距离
    float angle_resolution;        // 角度分辨率(弧度)
    int bin_count;                 // 角度区间数量

    PolarHistogram(float resolution) : angle_resolution(resolution) {
        bin_count = static_cast<int>(2 * M_PI / angle_resolution);
        distances.resize(bin_count, INFINITY);  // 初始化为无穷远（无障碍物）
    }
};

class LocalPlanner {
private:
    // ROS相关成员
    ros::NodeHandle nh;
    ros::Subscriber local_pos_sub;      // 当前位置订阅
    ros::Subscriber planner_cmd_sub;    // 规划指令订阅
    ros::Subscriber point_cloud_sub;    // 点云订阅
    ros::Publisher path_pub;            // 路径发布
    ros::Publisher target_pos_pub;      // 目标位置发布
    ros::Publisher target_vel_pub;      // 目标速度发布

    // 状态与配置
    mavros_msgs::State current_state;
    geometry_msgs::PoseStamped current_pose;  // 当前位置
    apoc_pkg::local_planner_cmd goal_cmd;     // 目标指令
    nav_msgs::Path planned_path;              // 规划路径

    // 算法参数
    float safe_radius;           // 安全半径(米)
    float node_distance;         // 路径节点间距(米)
    int max_expand_nodes;        // 最大扩展节点数
    float max_planning_range;    // 最大规划范围(米)
    float angle_resolution;      // 角度分辨率(弧度)
    float cruise_velocity;       // 巡航速度(米/秒)

    // 内部状态
    PolarHistogram histogram;    // 障碍物极坐标直方图
    std::vector<PathNode> path_tree;  // 路径搜索树
    std::deque<Eigen::Vector3f> waypoints;  // 航点队列
    ros::Time last_update_time;

    // 回调函数
    void localPosCallback(const geometry_msgs::PoseStamped::ConstPtr& msg);
    void plannerCmdCallback(const apoc_pkg::local_planner_cmd::ConstPtr& msg);
    void pointCloudCallback(const PointCloud::ConstPtr& msg);

    // 辅助函数
    Eigen::Vector3f poseToEigen(const geometry_msgs::PoseStamped& pose);
    geometry_msgs::PoseStamped eigenToPose(const Eigen::Vector3f& vec);
    float calculateDistance(const Eigen::Vector3f& a, const Eigen::Vector3f& b);
    int angleToBin(float angle);  // 将角度转换为直方图bin索引
    float binToAngle(int bin);    // 将直方图bin索引转换为角度

public:
    LocalPlanner();

    // 核心算法函数
    void buildPolarHistogram(const PointCloud::ConstPtr& cloud);  // 构建障碍物直方图
    bool generatePath();  // 生成路径
    void generateWaypoints();  // 生成航点
    void publishControlCommands();  // 发布控制指令

    // 主循环函数
    void run();
};

#endif  // LOCAL_PLANNER_H

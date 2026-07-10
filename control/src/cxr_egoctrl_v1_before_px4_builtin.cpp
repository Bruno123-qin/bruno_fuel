/*****************************************************************************************
 * 自定义控制器跟踪egoplanner轨迹 (V2核心算法 + V1接口)
 * 采用前馈+PD控制，带速度限制和终点减速功能
 * 本代码采用的mavros的速度控制进行跟踪
 * 编译成功后直接运行就行，遥控器先position模式起飞，然后rviz打点，再切offborad模式即可
 ******************************************************************************************/
#include <ros/ros.h>
#include <visualization_msgs/Marker.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/Joy.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/CommandLong.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/PositionTarget.h>
#include<mavros_msgs/RCIn.h>
#include "quadrotor_msgs/PositionCommand.h"
#include<nav_msgs/Odometry.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <geometry_msgs/Point.h>
#define PI 3.14159265358979
#define VELOCITY2D_CONTROL 0b011111000111 //设置好对应的掩码，从右往左依次对应PX/PY/PZ/VX/VY/VZ/AX/AY/AZ/FORCE/YAW/YAW-RATE
// 设置掩码时注意要用的就加上去，用的就不加，这里保持使用VX/VY/VZ/YAW_RATE, 不改坐标系语义

visualization_msgs::Marker trackpoint;
ros::Publisher *pubMarkerPointer;
unsigned short velocity_mask = VELOCITY2D_CONTROL;
mavros_msgs::PositionTarget current_goal;
mavros_msgs::RCIn rc;
int rc_value, flag = 0, flag1 = 0;
nav_msgs::Odometry position_msg;
geometry_msgs::PoseStamped target_pos;
mavros_msgs::State current_state;
float position_x_begin, position_y_begin, position_z_begin, yaw_begin;
bool get_first_pos = false;
float position_x, position_y, position_z, current_yaw, targetpos_x, targetpos_y;
float ego_pos_x, ego_pos_y, ego_pos_z, ego_vel_x, ego_vel_y, ego_vel_z, ego_a_x, ego_a_y, ego_a_z, ego_yaw, ego_yaw_rate; //EGO planner information
bool receive = false;//触发轨迹的条件判断
float pi = 3.14159265;

// ==================== V2新增参数 ====================
// const double stop_dist = 0.6;    // 终点减速距离 (建议: 速度3m/s时设0.7-1.0m)
// const double stop_dist = 1.2;    // 保守配置: 提前减速
// const double stop_dist = 0.8;    // 平衡安全与跟踪: 仍提前减速, 但不过早关闭前馈
const double stop_dist = 0.6;    // 恢复原始终点减速距离
// const double max_vel = 1.2;      // 最大速度限制 (m/s)
// const double max_vel = 0.8;      // 保守配置: 控制器目标速度上限
// const double max_vel = 1.0;      // 跟踪增强: 控制器保留高于规划器的追赶余量
// const double max_vel = 1.2;      // 恢复原始控制器目标速度上限
double max_vel = 2.0;      // 与规划器max_vel一致, 启动时再从参数服务器同步
// const double max_vel_xy = 2.0;   // XY轴最大速度
// const double max_vel_xy = 0.8;   // 保守配置: 水平速度限幅
// const double max_vel_xy = 1.0;   // 跟踪增强: 水平速度上限略高于规划速度
const double max_vel_xy = 2.0;   // 恢复原始水平速度限幅
double max_vel_xy_runtime = 2.0; // 与规划器同步后的水平速度限幅
// const double max_vel_z = 1.5;    // Z轴最大速度
// const double max_vel_z = 0.5;    // 保守配置: 垂直速度限幅
// const double max_vel_z = 0.6;    // 跟踪增强: 垂向保留少量追赶余量
// const double max_vel_z = 1.5;    // 恢复原始垂直速度限幅
double max_vel_z = 2.0;    // 与规划器max_vel一致, 不额外压低垂向速度

// PD参数 (根据速度调整)
// const double px = 1.2;    // X轴P增益
// const double px = 0.8;    // 保守配置: 降低位置跟踪激进程度
// const double px = 1.0;    // 平衡配置: 提高位置误差修正能力
const double px = 1.2;    // 恢复原始X轴P增益
// const double dx = 0.3;    // X轴D增益 (抑制震荡)
// const double dx = 0.45;   // 保守配置: 增大阻尼
// const double dx = 0.35;   // 平衡配置: 保留阻尼, 避免阻尼过大拖慢响应
const double dx = 0.3;   // 恢复原始X轴D增益
// const double py = 1.2;    // Y轴P增益
// const double py = 0.8;    // 保守配置: 降低位置跟踪激进程度
// const double py = 1.0;    // 平衡配置: 提高位置误差修正能力
const double py = 1.2;    // 恢复原始Y轴P增益
// const double dy = 0.3;    // Y轴D增益
// const double dy = 0.45;   // 保守配置: 增大阻尼
// const double dy = 0.35;   // 平衡配置: 保留阻尼, 避免阻尼过大拖慢响应
const double dy = 0.3;   // 恢复原始Y轴D增益
// const double pz = 1.0;    // Z轴P增益
// const double pz = 0.7;    // 保守配置: 减小垂向修正
// const double pz = 0.85;    // 平衡配置: 适度提升垂向跟踪
const double pz = 1.0;    // 恢复原始Z轴P增益
// const double dz = 0.1;    // Z轴D增益
// const double dz = 0.2;    // 保守配置: 增大垂向阻尼
// const double dz = 0.15;    // 平衡配置: 减小垂向拖滞
const double dz = 0.1;    // 恢复原始Z轴D增益

// const double yaw_rate_gain = 2.0;    // 偏航角速度P增益
// const double yaw_rate_gain = 1.0;    // 保守配置: 避免过快偏航
const double yaw_rate_gain = 2.0;    // 恢复原始偏航角速度P增益
// const double max_yaw_rate = 180.0;   // 最大偏航角速度 (度/秒)
// const double max_yaw_rate = 45.0;    // 保守配置: 限制偏航速度
const double max_yaw_rate = 180.0;   // 恢复原始最大偏航角速度
// const double feedforward_gain = 0.8; // 前馈增益 (0.6-0.9)
// const double feedforward_gain = 0.3; // 保守配置: 减少前馈带来的冲得过猛
// const double feedforward_gain = 0.55; // 平衡配置: 增强对移动参考轨迹的同步能力
// const double feedforward_gain = 0.8; // 恢复原始前馈增益
double feedforward_gain = 1.0; // 与规划器速度一致: 全量采用规划速度前馈

double feedforward_x, feedforward_y, feedforward_z;
double des_vx, des_vy, des_vz;
double curr_vx, curr_vy, curr_vz;
bool reach_goal = false;
// double feed_gain = 0.8;
// double feed_gain = 0.3;
// double feed_gain = 0.55;
// double feed_gain = 0.8;
double feed_gain = 1.0;

// ==================== V2新增函数 ====================
// 无人机到目标点的距离
double uav_to_goal(double x, double y)
{
    double dist = sqrt(pow(x - position_x, 2) + pow(y - position_y, 2));
    return dist;
}

// 偏航角速度计算 (带角度归一化和限幅)
double plan_yaw_rate()
{
    double the = ego_yaw - current_yaw;
    // 角度归一化到 [-PI, PI]
    if (the > PI)
        the -= 2 * PI;
    else if (the < -PI)
        the += 2 * PI;
    // 限幅
    if (the * 180 / PI > max_yaw_rate)
        the = max_yaw_rate * PI / 180;
    else if (the * 180 / PI < -max_yaw_rate)
        the = -max_yaw_rate * PI / 180;
    return the;
}

// 计算机体坐标系下的位置误差
geometry_msgs::Point vel_command(double x, double y, double z)
{
    geometry_msgs::Point vel;
    vel.x = (x - position_x) * cos(current_yaw) + (y - position_y) * sin(current_yaw);
    vel.y = -(x - position_x) * sin(current_yaw) + (y - position_y) * cos(current_yaw);
    vel.z = z - position_z;
    return vel;
}

// 速度限幅辅助函数
double clamp_velocity(double vel, double max_vel)
{
    if (vel > max_vel) return max_vel;
    if (vel < -max_vel) return -max_vel;
    return vel;
}

// ==================== 原有回调函数 ====================
void rc_cb(const mavros_msgs::RCIn::ConstPtr& msg)
{
    rc = *msg;
    rc_value = rc.channels[4];
}

void state_cb(const mavros_msgs::State::ConstPtr& msg)
{
    current_state = *msg;
}

//read vehicle odometry
void position_cb(const nav_msgs::Odometry::ConstPtr& msg)
{
    position_msg = *msg;
    tf2::Quaternion quat;
    tf2::convert(msg->pose.pose.orientation, quat);
    double roll, pitch, yaw;
    tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw);

    if (!get_first_pos) {
        position_x_begin = position_msg.pose.pose.position.x;
        position_y_begin = position_msg.pose.pose.position.y;
        position_z_begin = position_msg.pose.pose.position.z;
        yaw_begin = yaw;
        get_first_pos = true;
    }
    position_x = position_msg.pose.pose.position.x - position_x_begin;
    position_y = position_msg.pose.pose.position.y - position_y_begin;
    position_z = position_msg.pose.pose.position.z - position_z_begin;
    current_yaw = yaw;
    // 获取当前速度 (用于D项)
    curr_vx = msg->twist.twist.linear.x;
    curr_vy = msg->twist.twist.linear.y;
    curr_vz = msg->twist.twist.linear.z;
}

void target_cb(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
    target_pos = *msg;
    targetpos_x = target_pos.pose.position.x - position_x_begin;
    targetpos_y = target_pos.pose.position.y - position_y_begin;
    receive = true;
}

//读取ego里的位置速度加速度yaw和yaw-dot信息
void twist_cb(const quadrotor_msgs::PositionCommand::ConstPtr& msg)
{
    receive = true;
    ego_pos_x = msg->position.x;
    ego_pos_y = msg->position.y;
    ego_pos_z = msg->position.z;
    ego_vel_x = msg->velocity.x;
    ego_vel_y = msg->velocity.y;
    ego_vel_z = msg->velocity.z;
    ego_yaw = msg->yaw + yaw_begin;
    ego_yaw_rate = msg->yaw_dot;
    
    // 将速度转换到机体坐标系 (作为前馈)
    feedforward_x = ego_vel_x * cos(current_yaw) + ego_vel_y * sin(current_yaw);
    feedforward_y = -ego_vel_x * sin(current_yaw) + ego_vel_y * cos(current_yaw);
    feedforward_z = ego_vel_z;
    
    // ==================== V2新增: 可视化跟踪点 ====================
    trackpoint.header.frame_id = "world";
    trackpoint.ns = "track_drone";
    trackpoint.id = 0;
    trackpoint.type = visualization_msgs::Marker::SPHERE;
    trackpoint.action = visualization_msgs::Marker::ADD;
    trackpoint.scale.x = 0.3;
    trackpoint.scale.y = 0.3;
    trackpoint.scale.z = 0.3;
    trackpoint.color.a = 1.0;
    trackpoint.color.r = 0.0;
    trackpoint.color.g = 1.0;
    trackpoint.color.b = 0.0;
    trackpoint.pose.position.x = ego_pos_x;
    trackpoint.pose.position.y = ego_pos_y;
    trackpoint.pose.position.z = ego_pos_z;
    pubMarkerPointer->publish(trackpoint);
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "cxr_egoctrl_v2_interface");
    setlocale(LC_ALL, "");
    ros::NodeHandle nh;
    double planner_max_vel = 2.0;
    nh.param("/exploration_node/manager/max_vel", planner_max_vel, 2.0);
    max_vel = planner_max_vel;
    max_vel_xy_runtime = planner_max_vel;
    max_vel_z = planner_max_vel;
    feedforward_gain = 1.0;
    feed_gain = feedforward_gain;

    std::cout << "=== Ego Controller V2 (V1 Interface Version) ===" << std::endl;
    std::cout << "Max Velocity: " << max_vel << " m/s" << std::endl;
    std::cout << "PD Gains: P=" << px << ", D=" << dx << std::endl;
    std::cout << "================================================" << std::endl;
    
    ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>
    ("/iris_0/mavros/state", 10, state_cb);
    ros::Publisher local_pos_pub = nh.advertise<mavros_msgs::PositionTarget>
    ("/iris_0/mavros/setpoint_raw/local", 1);
    
    ros::Publisher pubMarker = nh.advertise<visualization_msgs::Marker>("/track_drone_point", 5);
    pubMarkerPointer = &pubMarker;
    
    ros::Subscriber rc_sub = nh.subscribe<mavros_msgs::RCIn>
    ("/mavros/rc/in", 10, rc_cb);
    ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>
    ("/mavros/cmd/arming");
    ros::ServiceClient command_client = nh.serviceClient<mavros_msgs::CommandLong>
    ("/mavros/cmd/command");
    ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>
    ("/mavros/set_mode");
    ros::Subscriber twist_sub = nh.subscribe<quadrotor_msgs::PositionCommand>
    ("/planning/pos_cmd", 10, twist_cb);
    ros::Subscriber target_sub = nh.subscribe<geometry_msgs::PoseStamped>
    ("move_base_simple/goal", 10, target_cb);
    ros::Subscriber position_sub = nh.subscribe<nav_msgs::Odometry>
    ("/iris_0/mavros/local_position/odom", 10, position_cb);
    // ros::Rate rate(50.0);
    ros::Rate rate(100.0);
    
    while(ros::ok() && !current_state.connected)
    {
        ros::spinOnce();
        rate.sleep();
    }

    //send a few setpoints before starting
    for(int i = 100; ros::ok() && i > 0; --i)
    {
        current_goal.coordinate_frame = mavros_msgs::PositionTarget::FRAME_BODY_NED;
        current_goal.type_mask = velocity_mask;
        current_goal.velocity.x = 0;
        current_goal.velocity.y = 0;
        // current_goal.velocity.z = 1.0;
        // current_goal.velocity.z = 0.3;
        current_goal.velocity.z = 1.0;
        current_goal.yaw_rate = 0;
        local_pos_pub.publish(current_goal);
        ros::spinOnce();
        rate.sleep();
    }
    
    // ==================== 主控制循环 ====================
    while(ros::ok())
    {
        // ========== 悬停模式 (无轨迹) ==========
        if(!receive)
        {
            current_goal.coordinate_frame = mavros_msgs::PositionTarget::FRAME_BODY_NED;
            current_goal.header.stamp = ros::Time::now();
            current_goal.type_mask = velocity_mask;
            // 悬停在起飞点上方1米
            // current_goal.velocity.x = (position_x_begin - position_x) * 1.0;
            // current_goal.velocity.x = (position_x_begin - position_x) * 0.4;
            current_goal.velocity.x = (position_x_begin - position_x) * 1.0;
            // current_goal.velocity.y = (position_y_begin - position_y) * 1.0;
            // current_goal.velocity.y = (position_y_begin - position_y) * 0.4;
            current_goal.velocity.y = (position_y_begin - position_y) * 1.0;
            // current_goal.velocity.z = (position_z_begin + 1.0 - position_z) * 1.0;
            // current_goal.velocity.z = (position_z_begin + 1.0 - position_z) * 0.3;
            current_goal.velocity.z = (position_z_begin + 1.0 - position_z) * 1.0;
            current_goal.yaw_rate = 0;
            ROS_INFO_THROTTLE(1, "等待轨迹... 悬停模式");
        }
        
        // ========== 轨迹跟踪模式 ==========
        if(receive)
        {
            // ----- 终点判断 (到达目标点附近时减速) -----
            double dist_to_goal = uav_to_goal(targetpos_x, targetpos_y);
            double dist_to_ego = uav_to_goal(ego_pos_x, ego_pos_y);
            
            if(dist_to_goal < (stop_dist + dist_to_ego))
            {
                feed_gain = 0;        // 关闭前馈
                reach_goal = true;
            }
            else
            {
                feed_gain = feedforward_gain;  // 启用前馈
                reach_goal = false;
            }
            
            // ----- 计算位置误差 (机体坐标系) -----
            geometry_msgs::Point pos_error = vel_command(ego_pos_x, ego_pos_y, ego_pos_z);
            
            // ----- 前馈 + PD 控制 -----
            des_vx = feed_gain * feedforward_x + px * pos_error.x - dx * curr_vx;
            des_vy = feed_gain * feedforward_y + py * pos_error.y - dy * curr_vy;
            des_vz = feed_gain * feedforward_z + pz * pos_error.z - dz * curr_vz;
            
            // ----- 速度限幅 -----
            current_goal.coordinate_frame = mavros_msgs::PositionTarget::FRAME_BODY_NED;
            current_goal.header.stamp = ros::Time::now();
            current_goal.type_mask = velocity_mask;
            
            // X轴限幅
            current_goal.velocity.x = clamp_velocity(des_vx, max_vel_xy_runtime);
            // Y轴限幅
            current_goal.velocity.y = clamp_velocity(des_vy, max_vel_xy_runtime);
            // Z轴限幅
            current_goal.velocity.z = clamp_velocity(des_vz, max_vel_z);
            
            // ----- 偏航角速度控制 -----
            current_goal.yaw_rate = yaw_rate_gain * plan_yaw_rate();
            
            // ----- 调试信息 (每50帧打印一次) -----
            static int print_count = 0;
            if(++print_count % 50 == 0) {
                ROS_INFO("跟踪状态: 误差=[%.2f,%.2f,%.2f] | 速度=[%.2f,%.2f,%.2f] | 到达=%d",
                         pos_error.x, pos_error.y, pos_error.z,
                         current_goal.velocity.x, current_goal.velocity.y, current_goal.velocity.z,
                         reach_goal);
            }
        }
        
        local_pos_pub.publish(current_goal);
        ros::spinOnce();
        rate.sleep();
    }

    return 0;
}

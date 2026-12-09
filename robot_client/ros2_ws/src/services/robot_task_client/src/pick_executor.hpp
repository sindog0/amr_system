#pragma once
#include <string>
#include <functional>
#include <optional>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <control_msgs/action/gripper_command.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

namespace robot_task_client
{
    // ==========================================
    // 1. 数据结构定义
    // ==========================================

    // 定义抓取目标的结构体，包含物体ID以及三个关键的空间位姿
    struct PickTarget
    {
        std::string object_id; // 目标物体的唯一标识符（如 "red_cube_1"）

        // Poses describe the configured end-effector link in the same frame.
        // 以下三个位姿均描述配置的末端执行器（夹爪）在同一坐标系下的目标位置
        geometry_msgs::msg::PoseStamped pregrasp; // 预抓取点：物体上方安全的悬停点
        geometry_msgs::msg::PoseStamped grasp;    // 抓取点：夹爪闭合时夹爪中心所在的精确位置
        geometry_msgs::msg::PoseStamped retreat;  // 撤退点：抓取完成后安全撤离的目标点

        double lift_m = 0.03; // 抓取后垂直抬起的高度（单位：米），默认抬起3厘米
    };

    // 枚举类：定义抓取任务的各个执行步骤（用于状态机追踪和错误定位）
    enum class PickStep
    {
        ValidateTarget, // 步骤1：校验目标点是否合法（如是否在工作空间内）
        OpenGripper,    // 步骤2：张开夹爪
        MoveToPregrasp, // 步骤3：移动到预抓取点（通常使用自由空间规划）
        Approach,       // 步骤4：靠近物体（通常使用笛卡尔直线规划垂直下降）
        CloseGripper,   // 步骤5：闭合夹爪抓取物体
        Lift,           // 步骤6：垂直抬起物体
        Retreat,        // 步骤7：撤退到安全位置
        VerifyGrasp,    // 步骤8：验证是否成功夹取（如检查夹爪电流或视觉反馈）
    };

    // 枚举类：定义抓取任务的最终结果状态
    enum class PickOutcome
    {
        Succeeded,  // 成功：顺利完成所有步骤并确认抓取
        Failed,     // 失败：中途发生错误（如规划失败、动作超时）导致任务中止
        Canceled,
        Unverified, // 未验证：动作执行完毕，但无法100%确认是否夹住物体
    };

    // 结构体：封装抓取任务的完整执行结果
    struct PickResult
    {
        PickOutcome outcome; // 最终结果状态（成功/失败/未验证）
        PickStep step;       // 如果失败，记录具体是在哪一步失败的
        std::string detail;  // 详细的错误日志或附加信息
    };

    // 结构体：抓取执行器的配置参数选项
    struct PickOptions
    {
        std::string planning_group = "gen3_arm";                // MoveIt 规划组名称（指定控制哪些关节）
        std::string end_effector_link = "gen3_end_effector_link"; // 末端执行器连杆名称（指定以哪个部件为基准移动）
        std::string gripper_action = "/gen3_gripper_controller/gripper_cmd"; // 夹爪控制的 Action 接口名称

        double open_position_rad = 0.0;    // 夹爪完全张开时的关节角度（弧度）
        double close_position_rad = 0.79;  // 夹爪闭合抓取时的关节角度（弧度）
        double velocity_scaling = 0.1;     // 最大速度缩放比例（0.0~1.0，0.1表示用10%的速度慢速执行）
        double acceleration_scaling = 0.1; // 最大加速度缩放比例（0.0~1.0，防止起步/刹车过猛）
        double cartesian_step_m = 0.005;   // 笛卡尔直线规划的步长（单位：米，越小轨迹越平滑）
    };

    // ==========================================
    // 2. 核心执行器类
    // ==========================================

    // 机械臂抓取任务执行器类
    class PickExecutor
    {
    public:
        // 构造函数：传入 ROS 2 节点指针和配置选项
        explicit PickExecutor(
            const rclcpp::Node::SharedPtr &node,
            PickOptions options = {});

        // Run one pick while another thread spins the ROS executor.
        // Callers must serialize runs.
        // 核心执行接口：运行一次完整的抓取任务。
        // 注意：调用此函数时，需确保有其他线程在 spin ROS 执行器；且外部调用者必须保证串行调用（不能并发执行）。
        // [[nodiscard]] 提示编译器：如果调用者忽略了返回值（即忽略了抓取结果），应给出警告。
        [[nodiscard]] PickResult run(
            const PickTarget &target,
            const std::function<bool()> &canceled = {},
            const std::function<std::optional<std::string>(PickStep)> &verify = {});

    private:
        using GripperAction = control_msgs::action::GripperCommand;                 // 夹爪 Action 类型
        using MoveGroup = moveit::planning_interface::MoveGroupInterface;           // MoveIt 规划接口类型
        using PoseStamped = geometry_msgs::msg::PoseStamped;                        // 带时间戳的位姿类型
        
        // Each helper returns an error message on failure.
        // 以下四个私有辅助函数：如果操作成功返回 std::nullopt，如果失败返回包含错误信息的 std::string
        
        // 辅助函数1：校验目标点（如检查坐标是否越界）
        std::optional<std::string> validate_target(const PickTarget &target) const;
        
        // 辅助函数2：控制夹爪（发送 Action 请求，参数为开合角度和是否为闭合动作）
        std::optional<std::string> command_gripper(
            double position_rad, bool closing, bool verify_after_lift = false);
        
        // 辅助函数3：自由空间移动（调用 MoveIt 自动规划无碰撞路径移动到目标位姿）
        std::optional<std::string> move_to_pose(const PoseStamped &target);
        
        // 辅助函数4：笛卡尔直线移动（调用 MoveIt 规划绝对的直线路径，用于精细的下降和抬起）
        std::optional<std::string> move_cartesian(const PoseStamped &target);

        // ==========================================
        // 3. 类成员变量
        // ==========================================
        rclcpp::Node::SharedPtr node_;                  // ROS 2 节点指针
        PickOptions options_;                           // 抓取任务的配置参数
        MoveGroup move_group_;                          // MoveIt 运动规划接口实例（控制机械臂）
        rclcpp_action::Client<GripperAction>::SharedPtr gripper_client_; // 夹爪 Action 客户端实例（控制夹爪）
    };
}
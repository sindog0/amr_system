#include "pick_executor.hpp"
#include "factory_rack_scene.hpp"
#include <utility>

#include <chrono>
#include <cmath>
#include <exception>
#include <future>
#include <vector>
#include <thread>

#include <rclcpp/wait_for_message.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <moveit_msgs/msg/robot_trajectory.hpp>

namespace robot_task_client
{
    namespace
    {
        std::optional<double> gripper_position(const rclcpp::Node::SharedPtr &node)
        {
            using namespace std::chrono_literals;
            auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
            rclcpp::SubscriptionOptions options;
            options.callback_group = group;
            auto subscriber = node->create_subscription<sensor_msgs::msg::JointState>(
                "/joint_states", rclcpp::SensorDataQoS(),
                [](sensor_msgs::msg::JointState::ConstSharedPtr) {}, options);
            sensor_msgs::msg::JointState state;
            if (!rclcpp::wait_for_message(
                state, subscriber, node->get_node_base_interface()->get_context(), 1s))
            {
                return std::nullopt;
            }
            for (std::size_t i = 0; i < state.name.size() && i < state.position.size(); ++i)
            {
                if (state.name[i] == "gen3_robotiq_85_left_knuckle_joint" &&
                    std::isfinite(state.position[i]))
                {
                    return state.position[i];
                }
            }
            return std::nullopt;
        }
    }  // namespace

    PickExecutor::PickExecutor(
        const rclcpp::Node::SharedPtr &node,
        PickOptions options)
        : node_(node),
          options_(std::move(options)),
          move_group_(node_, options_.planning_group),
          gripper_client_(rclcpp_action::create_client<GripperAction>(
              node_, options_.gripper_action))
    {
        move_group_.setEndEffectorLink(options_.end_effector_link);
        move_group_.setMaxVelocityScalingFactor(options_.velocity_scaling);
        move_group_.setMaxAccelerationScalingFactor(options_.acceleration_scaling);
        move_group_.setPlanningTime(5.0);
    }

    PickResult PickExecutor::run(
        const PickTarget &target,
        const std::function<bool()> &canceled,
        const std::function<std::optional<std::string>(PickStep)> &verify)
    {
        PickStep step = PickStep::ValidateTarget;

        try
        {
            if (const auto error = validate_target(target))
            {
                return {PickOutcome::Failed, step, *error};
            }

            FactoryRackScene rack_scene(node_);
            rack_scene.load();

            step = PickStep::OpenGripper;
            if (canceled && canceled())
            {
                return {PickOutcome::Canceled, step, "PICK_CANCELED"};
            }
            if (const auto error = command_gripper(options_.open_position_rad, false))
            {
                return {PickOutcome::Failed, step, *error};
            }

            step = PickStep::MoveToPregrasp;
            if (canceled && canceled())
            {
                return {PickOutcome::Canceled, step, "PICK_CANCELED"};
            }
            if (const auto error = move_to_pose(target.pregrasp))
            {
                return {PickOutcome::Failed, step, *error};
            }

            step = PickStep::Approach;
            if (canceled && canceled())
            {
                return {PickOutcome::Canceled, step, "PICK_CANCELED"};
            }
            if (const auto error = move_cartesian(target.grasp))
            {
                return {PickOutcome::Failed, step, "APPROACH: " + *error};
            }

            step = PickStep::CloseGripper;
            if (canceled && canceled())
            {
                return {PickOutcome::Canceled, step, "PICK_CANCELED"};
            }
            if (const auto error = command_gripper(options_.close_position_rad, true, static_cast<bool>(verify)))
            {
                return {PickOutcome::Failed, step, *error};
            }

            step = PickStep::Lift;
            if (canceled && canceled())
            {
                return {PickOutcome::Canceled, step, "PICK_CANCELED"};
            }
            auto lift = target.grasp;
            lift.pose.position.z += target.lift_m;
            if (const auto error = move_cartesian(lift))
            {
                return {PickOutcome::Failed, step, "LIFT: " + *error};
            }

            if (verify)
            {
                if (const auto error = verify(PickStep::Lift))
                {
                    return {PickOutcome::Failed, step, *error};
                }
            }

            step = PickStep::Retreat;
            if (canceled && canceled())
            {
                return {PickOutcome::Canceled, step, "PICK_CANCELED"};
            }
            if (const auto error = move_cartesian(target.retreat))
            {
                return {PickOutcome::Failed, step, "RETREAT: " + *error};
            }

            if (canceled && canceled())
            {
                return {PickOutcome::Canceled, step, "PICK_CANCELED"};
            }
            if (verify)
            {
                if (const auto error = verify(PickStep::Retreat))
                {
                    return {PickOutcome::Failed, step, *error};
                }
                return {PickOutcome::Succeeded, PickStep::VerifyGrasp, "CARTON_PICKED"};
            }

            return {
                PickOutcome::Unverified,
                PickStep::VerifyGrasp,
                "Motion completed. Check whether " + target.object_id +
                    " stayed between the fingers during lift and retreat."};
        }
        catch (const std::exception &error)
        {
            return {PickOutcome::Failed, step, error.what()};
        }
    }

    std::optional<std::string> PickExecutor::validate_target(
        const PickTarget &target) const
    {
        if (target.object_id.empty())
        {
            return "OBJECT_ID_REQUIRED";
        }
        // Restrict the demo to an upright frame so that +Z means lift.
        if (target.pregrasp.header.frame_id != "base_footprint" ||
            target.grasp.header.frame_id != target.pregrasp.header.frame_id ||
            target.retreat.header.frame_id != target.pregrasp.header.frame_id)
        {
            return "TARGET_POSES_MUST_USE_BASE_FOOTPRINT";
        }

        if (!std::isfinite(target.lift_m) || target.lift_m <= 0.0)
        {
            return "INVALID_LIFT_DISTANCE";
        }

        for (const auto *stamped : {&target.pregrasp, &target.grasp, &target.retreat})
        {
            const auto &p = stamped->pose.position;
            const auto &q = stamped->pose.orientation;

            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
                !std::isfinite(q.x) || !std::isfinite(q.y) ||
                !std::isfinite(q.z) || !std::isfinite(q.w))
            {
                return "NON_FINITE_TARGET_POSE";
            }

            const double norm_squared = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
            if (std::abs(norm_squared - 1.0) > 1e-3)
            {
                return "TARGET_QUATERNION_MUST_BE_NORMALIZED";
            }
        }

        return std::nullopt;
    }

    std::optional<std::string> PickExecutor::command_gripper(
        double position_rad, bool closing, bool verify_after_lift)
    {
        using namespace std::chrono_literals;
        using ResultCode = rclcpp_action::ResultCode;

        if (!gripper_client_->wait_for_action_server(3s))
        {
            return "GRIPPER_ACTION_UNAVAILABLE";
        }

        GripperAction::Goal goal;
        goal.command.position = position_rad;
        goal.command.max_effort = 0.0;

        auto acceptance = gripper_client_->async_send_goal(goal);
        while (acceptance.wait_for(100ms) != std::future_status::ready)
        {
            if (!rclcpp::ok())
            {
                return "ROS_SHUTDOWN_WHILE_WAITING_FOR_GRIPPER";
            }
        }

        auto handle = acceptance.get();
        if (!handle)
        {
            return "GRIPPER_GOAL_REJECTED";
        }

        auto result_future = gripper_client_->async_get_result(handle);
        if (result_future.wait_for(8s) != std::future_status::ready)
        {
            gripper_client_->async_cancel_goal(handle);
            if (result_future.wait_for(2s) != std::future_status::ready)
            {
                return "GRIPPER_TIMED_OUT_CANCEL_UNCONFIRMED";
            }
            const auto result = result_future.get();
            if (closing && verify_after_lift && result.code == ResultCode::CANCELED)
            {
                const auto first = gripper_position(node_);
                std::this_thread::sleep_for(300ms);
                const auto second = gripper_position(node_);
                if (first && second && std::abs(*first - *second) < 0.015 &&
                    *second > options_.open_position_rad + 0.08 &&
                    *second < position_rad - 0.02)
                {
                    RCLCPP_WARN(node_->get_logger(),
                        "Gripper stopped at %.3f rad after timeout. Testing carton lift.", *second);
                    return std::nullopt;
                }
            }
            return "GRIPPER_TIMED_OUT";
        }

        const auto result = result_future.get();
        if (!result.result)
        {
            return "GRIPPER_RESULT_MISSING";
        }

        if (result.code == ResultCode::SUCCEEDED && result.result->reached_goal)
        {
            return std::nullopt;
        }

        // Contact with a carton can stall the position-controlled fingers.
        // This permits a lift test. Cargo feedback is needed to verify a grasp.I
        if (closing && result.result->stalled &&
            (result.code == ResultCode::SUCCEEDED || result.code == ResultCode::ABORTED))
        {
            return std::nullopt;
        }

        return closing ? "GRIPPER_CLOSE_FAILED" : "GRIPPER_OPEN_FAILED";
    }

    std::optional<std::string> PickExecutor::move_to_pose(const PoseStamped &target)
    {
        move_group_.setStartStateToCurrentState();

        if (!move_group_.setPoseTarget(target, options_.end_effector_link))
        {
            move_group_.clearPoseTargets();
            return "INVALID_PREGRASP_TARGET";
        }

        MoveGroup::Plan plan;
        auto planned = move_group_.plan(plan);
        // Time parameterization can invalidate a path that passed OMPL's
        // discrete collision sampling. Ask for a fresh path in that case.
        for (int retry = 0;
             retry < 2 && planned == moveit::core::MoveItErrorCode::INVALID_MOTION_PLAN;
             ++retry)
        {
            planned = move_group_.plan(plan);
        }
        move_group_.clearPoseTargets();

        if (planned != moveit::core::MoveItErrorCode::SUCCESS)
        {
            return "PREGRASP_PLAN_FAILED";
        }

        if (move_group_.execute(plan) != moveit::core::MoveItErrorCode::SUCCESS)
        {
            return "PREGRASP_EXECUTION_FAILED";
        }

        return std::nullopt;
    }

    std::optional<std::string> PickExecutor::move_cartesian(const PoseStamped &target)
    {
        move_group_.setStartStateToCurrentState();
        move_group_.setPoseReferenceFrame(target.header.frame_id);

        moveit_msgs::msg::RobotTrajectory trajectory;
        const std::vector<geometry_msgs::msg::Pose> waypoints{target.pose};
        const double fraction = move_group_.computeCartesianPath(
            waypoints, options_.cartesian_step_m, trajectory, true);

        if (!std::isfinite(fraction) || fraction < 1.0 - 1e-6)
        {
            return "CARTESIAN_PATH_INCOMPLETE: " + std::to_string(fraction);
        }

        const auto &points = trajectory.joint_trajectory.points;
        if (points.size() < 2)
        {
            return "CARTESIAN_PATH_HAS_TOO_FEW_POINTS";
        }

        for (std::size_t i = 1; i < points.size(); ++i)
        {
            if (rclcpp::Duration(points[i].time_from_start) <=
                rclcpp::Duration(points[i - 1].time_from_start))
            {
                return "CARTESIAN_PATH_TIMESTAMPS_NOT_INCREASING";
            }
        }

        if (move_group_.execute(trajectory) != moveit::core::MoveItErrorCode::SUCCESS)
        {
            return "CARTESIAN_EXECUTION_FAILED";
        }

        return std::nullopt;
    }
}

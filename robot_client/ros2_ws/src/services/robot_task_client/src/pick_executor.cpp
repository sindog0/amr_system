#include "pick_executor.hpp"
#include <utility>

#include <chrono>
#include <cmath>
#include <exception>
#include <future>
#include <vector>

#include <moveit_msgs/msg/robot_trajectory.hpp>

namespace robot_task_client
{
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

    PickResult PickExecutor::run(const PickTarget &target)
    {
        PickStep step = PickStep::ValidateTarget;

        try
        {
            if (const auto error = validate_target(target))
            {
                return {PickOutcome::Failed, step, *error};
            }

            step = PickStep::OpenGripper;
            if (const auto error = command_gripper(options_.open_position_rad, false))
            {
                return {PickOutcome::Failed, step, *error};
            }

            step = PickStep::MoveToPregrasp;
            if (const auto error = move_to_pose(target.pregrasp))
            {
                return {PickOutcome::Failed, step, *error};
            }

            step = PickStep::Approach;
            if (const auto error = move_cartesian(target.grasp))
            {
                return {PickOutcome::Failed, step, *error};
            }

            step = PickStep::CloseGripper;
            if (const auto error = command_gripper(options_.close_position_rad, true))
            {
                return {PickOutcome::Failed, step, *error};
            }

            step = PickStep::Lift;
            auto lift = target.grasp;
            lift.pose.position.z += target.lift_m;
            if (const auto error = move_cartesian(lift))
            {
                return {PickOutcome::Failed, step, *error};
            }

            step = PickStep::Retreat;
            if (const auto error = move_cartesian(target.retreat))
            {
                return {PickOutcome::Failed, step, *error};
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
        double position_rad, bool closing)
    {
        using namespace std::chrono_literals;
        using ResultCode = rclcpp_action::ResultCode;

        if(!gripper_client_->wait_for_action_server(3s)){
            return "GRIPPER_ACTION_UNAVAILABLE";
        }
    }
}
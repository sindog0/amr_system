#include <gtest/gtest.h>
#include "robot_task_executor/task.hpp"

namespace robot_task_executor
{
using P = TaskPhase;

TEST(TaskState, TerminalIsImmutable)
{
  Task t{"pick", TaskStep::Navigate};
  t.type = TaskType::NavigateAndPick;
  EXPECT_EQ(to_status(t).lifecycle, "IDLE");
  EXPECT_FALSE(advance(t, P::Succeeded));
  ASSERT_TRUE(advance(t, P::Accepted));
  EXPECT_EQ(to_status(t).state, "WAITING_NAV_ACCEPT");
  ASSERT_TRUE(advance(t, P::Running));
  EXPECT_EQ(to_status(t).step, "NAVIGATE_TO_RACK");
  t.step = TaskStep::Dock;
  EXPECT_EQ(to_status(t).state, "DOCKING");
  t.step = TaskStep::Pick;
  EXPECT_EQ(to_status(t).step, "DETECT_OBJECT");
  EXPECT_EQ(to_status(t).state, "PICKING");
  t.pick_step = "LIFT";
  ASSERT_TRUE(advance(t, P::Failed, "LIFT_END_STATE_MISMATCH gen3_joint_5"));
  EXPECT_FALSE(advance(t, P::Running));
  const auto status = to_status(t);
  EXPECT_EQ(status.error_code, "ARM_004");
  EXPECT_EQ(status.severity, 3);
  EXPECT_EQ(status.step, "LIFT");
  EXPECT_EQ(status.detail, "LIFT_END_STATE_MISMATCH gen3_joint_5");
}

TEST(TaskState, CancellationAndRejection)
{
  Task t{"cancel", TaskStep::Navigate};
  ASSERT_TRUE(advance(t, P::Accepted));
  ASSERT_TRUE(advance(t, P::Canceling));
  ASSERT_TRUE(advance(t, P::Running, "NAV2_CANCEL_REJECTED"));
  ASSERT_TRUE(advance(t, P::Canceling));
  ASSERT_TRUE(advance(t, P::Canceled));
  EXPECT_TRUE(t.fault.code.empty());
  EXPECT_FALSE(advance(t, P::Failed));
}

TEST(TaskState, FaultClassification)
{
  Task t{"nav", TaskStep::Navigate};
  t.nav_error_code = 205;
  EXPECT_EQ(classify(t).code, "NAV_007");
  t.step = TaskStep::Dock;
  t.detail = "TARGET_TAG_NOT_VISIBLE";
  EXPECT_EQ(classify(t).code, "DOCK_001");
  t.step = TaskStep::Pick;
  t.detail = "VISION_TIMEOUT";
  EXPECT_EQ(classify(t).code, "PER_007");
  t.detail = "GRIP_LOST_UNVERIFIED";
  EXPECT_EQ(classify(t).code, "GRIP_004");
  t.detail = "GRASP_UNVERIFIED";
  EXPECT_EQ(classify(t).code, "GRIP_005");
  t.detail = "WRIST_WRAP_RISK gen3_joint_7";
  EXPECT_EQ(classify(t).code, "ARM_003");
}
}  // namespace robot_task_executor

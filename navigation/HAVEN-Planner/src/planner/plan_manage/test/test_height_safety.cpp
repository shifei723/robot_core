#include <gtest/gtest.h>
#include "plan_manage/height_safety.hpp"
using haven_planner::HeightSafety;
TEST(HeightSafety, EmptyObservedFootprintHasNoCeiling) {
  HeightSafety s; EXPECT_TRUE(std::isinf(s.maxBaseHeight({0,0,0.28},0)));
}
TEST(HeightSafety, VoxelExtentAndClearanceAreAccountedFor) {
  HeightSafety s; s.occupied={{0,0,0.625}};
  EXPECT_NEAR(s.maxBaseHeight({0,0,0.28},0),0.242,1e-9);
}
TEST(HeightSafety, WallCannotBePassedByLowering) {
  HeightSafety s; s.occupied={{0,0,0.125},{0,0,0.625}};
  EXPECT_LT(s.maxBaseHeight({0,0,0.28},0),0.1722);
}
TEST(HeightSafety, RearMustClearBeforeStanding) {
  HeightSafety s; s.occupied={{0,-0.3,0.625}};
  EXPECT_NEAR(s.maxBaseHeight({0,0.05,0.2},M_PI/2),0.242,1e-9);
  EXPECT_TRUE(std::isinf(s.maxBaseHeight({0,0.2,0.2},M_PI/2)));
}
TEST(HeightSafety, ForwardSweepDetectsBeforeCurrentFootprint) {
  HeightSafety s; s.occupied={{0.65,0,0.625}};
  EXPECT_TRUE(std::isinf(s.maxBaseHeight({0,0,0.28},0)));
  EXPECT_NEAR(s.sweptMaxBaseHeight({0,0,0.28},0,0.3,0,1.0),0.242,1e-9);
}
TEST(HeightSafety, RotationChecksSweptFootprint) {
  HeightSafety s; s.occupied={{0,0.42,0.125}};
  EXPECT_TRUE(std::isinf(s.maxBaseHeight({0,0,0.28},0)));
  EXPECT_LT(s.sweptMaxBaseHeight({0,0,0.28},0,0,M_PI/2,1.0),0.1722);
}

#include "plan_manage/heading_tracker.hpp"
TEST(HeadingTracker, LongitudinalOvershootDoesNotReverseYaw) {
  const auto c=haven_planner::forwardHeadingCommand({0,1},{0,-0.02},0,0.8,0.35,0);
  EXPECT_DOUBLE_EQ(c.speed,0); EXPECT_NEAR(c.yaw,M_PI/2,1e-9);
}
TEST(HeadingTracker, LateralCorrectionIsBoundedAndForward) {
  const auto c=haven_planner::forwardHeadingCommand({0,1},{0.3,0},0,0.8,0.35,0);
  EXPECT_NEAR(c.yaw,M_PI/2-0.5,1e-9);
}
TEST(HeadingTracker, DegenerateReferenceKeepsHeading) {
  const auto c=haven_planner::forwardHeadingCommand({0,0},{0,-0.02},0,0.8,0.35,1.2);
  EXPECT_DOUBLE_EQ(c.speed,0); EXPECT_DOUBLE_EQ(c.yaw,1.2);
}

#include <plan_manage/wheel_height_envelope.hpp>
TEST(WheelHeightEnvelope, ConfiguredCeilingAndPhysicalLimitsTranslateTogether) {
  // The old hard-coded .328+.05 rejected .1722 under a .55 m ceiling
  // although the configured .34+.03 model admits it.
  for(double ground:{-1.2,-.07,0.,.4}) {
    EXPECT_TRUE(haven_planner::wheelHeightWithinEnvelope(ground+.1722,ground,.1722,.3922,.34,.03,ground+.55));
    EXPECT_FALSE(haven_planner::wheelHeightWithinEnvelope(ground+.1622,ground,.1722,.3922,.34,.03,ground+.55));
    EXPECT_FALSE(haven_planner::wheelHeightWithinEnvelope(ground+.19,ground,.1722,.3922,.34,.03,ground+.55));
  }
}
TEST(WheelHeightEnvelope, NoisyLowerBoundaryIsProjectedUpForCollisionChecks) {
 for(double ground:{-.4,0.,.2}) {
  EXPECT_TRUE(haven_planner::wheelHeightWithinEnvelope(ground+.1720,ground,.1722,.3922,.34,.03,ground+.55,.003));
  // Raw low measurement fits this ceiling, but the physical minimum does NOT.
  EXPECT_FALSE(haven_planner::wheelHeightWithinEnvelope(ground+.1720,ground,.1722,.3922,.34,.03,ground+.5420,.003));
  EXPECT_FALSE(haven_planner::wheelHeightWithinEnvelope(ground+.168,ground,.1722,.3922,.34,.03,ground+.55,.003));
 }
}
TEST(WheelHeightEnvelope, CurrentFkReferenceKeepsLoweringExecutableAfterVioDrift) {
 const double planned_ground=.0080437824;
 const double measured_z=.1812692851, measured_leg=.141723156, offset=.0322;
 const double current_ground=measured_z-measured_leg-offset;
 haven_planner::HeightCommandReference ref{planned_ground,current_ground,offset};
 const double planned_minimum=planned_ground+.14+offset;
 const double physical_minimum=ref.rebaseWorldTarget(planned_minimum);
 EXPECT_NEAR(physical_minimum-ref.currentOffset(),.14,1e-10);
 EXPECT_GT(planned_minimum,.18)<<"old frozen reference falsely rejected forward lowering";
 EXPECT_LT(physical_minimum,.18)<<"current physical minimum fits the measured .18 m cap";
 EXPECT_TRUE(haven_planner::wheelHeightWithinEnvelope(physical_minimum,current_ground,.1722,.3922,.34,.03,.55,.003));
}

TEST(HeightTrackingMode, HeightSafetyWithStaticSceneUsesSpatialProgress) {
 EXPECT_TRUE(useSpatialTrajectoryTracking(true,true,true,true,false,0.,.18));
 EXPECT_FALSE(useSpatialTrajectoryTracking(true,true,true,false,false,0.,.18));
 EXPECT_FALSE(useSpatialTrajectoryTracking(true,true,true,true,false,.2,.18));
 EXPECT_TRUE(useSpatialTrajectoryTracking(true,true,false,false,false,0.,0.));
 EXPECT_FALSE(useSpatialTrajectoryTracking(true,true,false,false,false,0.,.18));
 EXPECT_TRUE(useSpatialTrajectoryTracking(false,true,false,false,true,0.,0.));
}

#include "plan_manage/terminal_stop.hpp"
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

TEST(TerminalStop, PhysicalMotionCannotBeReportedAsStoppedAndHoldSurvivesDrift) {
 haven_planner::TerminalStop stop;stop.validate();
 auto moving=stop.step(25.632,.0354,.306,.182);
 EXPECT_TRUE(moving.braking);EXPECT_FALSE(moving.reached);EXPECT_EQ(moving.speed_cap,0.);
 EXPECT_FALSE(stop.step(26.,.10,.24,.01).reached);
 EXPECT_FALSE(stop.step(27.,.12,.01,.01).reached);
 EXPECT_TRUE(stop.step(27.51,.12,.01,.01).reached);
 auto drift=stop.step(28.,.24,.04,.2);EXPECT_TRUE(drift.reached);EXPECT_EQ(drift.speed_cap,0.);
 stop.reset();auto fresh=stop.step(29.,2.,0.,0.);EXPECT_FALSE(fresh.braking);EXPECT_GT(fresh.speed_cap,.3);
}
TEST(TerminalStop, SettlingMustBeContinuousAndBrakingAccountsForLagAndOverspeed) {
 haven_planner::TerminalStop stop;
 const auto nominal=stop.step(0.,.5,0.,0.);const auto overspeed=stop.step(.1,.5,.5,0.);
 EXPECT_LT(overspeed.speed_cap,nominal.speed_cap);
 EXPECT_LE(nominal.speed_cap*stop.lag+nominal.speed_cap*nominal.speed_cap/(2*stop.deceleration),.5-stop.capture_radius+1e-9);
 EXPECT_FALSE(stop.step(1.,.05,.01,.01).reached);
 EXPECT_FALSE(stop.step(1.4,.05,.01,.2).reached);
 EXPECT_FALSE(stop.step(1.8,.05,.01,.01).reached);
 EXPECT_FALSE(stop.step(2.2,.05,.01,.01).reached);
 EXPECT_TRUE(stop.step(2.31,.05,.01,.01).reached);
 haven_planner::TerminalStop bad;bad.deceleration=0.;EXPECT_THROW(bad.validate(),std::invalid_argument);
}

TEST(TerminalStop, LowSpeedEntryAvoidsAsymptoticCreep) {
 haven_planner::TerminalStop stop;
 auto entry=stop.step(1.,.09,.02,.01);EXPECT_TRUE(entry.braking);EXPECT_FALSE(entry.reached);
 EXPECT_TRUE(stop.step(1.51,.09,.01,.01).reached);
}

TEST(TerminalStop, FrameCorrectionBeforeCompletionCanReacquireButCompletedHoldIsStable) {
 haven_planner::TerminalStop stop;EXPECT_TRUE(stop.step(1.,.05,.2,0.).braking);
 stop.correctReference(.35,.15);EXPECT_FALSE(stop.step(1.1,.35,.1,0.).braking);
 EXPECT_TRUE(stop.step(2.,.05,0.,0.).braking);EXPECT_TRUE(stop.step(2.6,.05,0.,0.).reached);
 stop.correctReference(.4,.2);EXPECT_TRUE(stop.step(3.,.4,0.,0.).reached);
 haven_planner::TerminalStop noise;noise.step(1.,.05,.1,0.);noise.correctReference(.3,.01);
 EXPECT_TRUE(noise.step(2.,.3,.05,0.).braking);
}

TEST(TerminalStop, AccumulatedSmallReferenceCorrectionsCanReleaseIncompleteBraking) {
 haven_planner::TerminalStop stop;EXPECT_TRUE(stop.step(1.,.05,.1,0.).braking);
 stop.correctReference(.12,.01);EXPECT_TRUE(stop.step(1.1,.12,.1,0.).braking);
 stop.correctReference(.19,.01);EXPECT_TRUE(stop.step(1.2,.19,.1,0.).braking);
 stop.correctReference(.24,.01);EXPECT_FALSE(stop.step(1.3,.24,.1,0.).braking);
 // Pure odometry distance drift, without reference changes, cannot release it.
 haven_planner::TerminalStop odom;odom.step(1.,.05,.1,0.);
 odom.correctReference(.4,0.);EXPECT_TRUE(odom.step(2.,.4,0.,0.).braking);
}

TEST(TerminalStop, PositionGoalSetCapturesOnlyWhenStoppingEnvelopeFits) {
 haven_planner::TerminalStop slow;
 EXPECT_TRUE(slow.step(1.,.14,.02,.3).braking);
 // Real angular feedback prevents completion during residual rotation.
 EXPECT_FALSE(slow.step(2.,.14,.01,.3).reached);
 EXPECT_FALSE(slow.step(3.,.14,.01,.01).reached);
 EXPECT_TRUE(slow.step(3.51,.14,.01,.01).reached);
 haven_planner::TerminalStop fast;
 EXPECT_FALSE(fast.step(1.,.14,.3,0.).braking);
 haven_planner::TerminalStop outside;
 EXPECT_FALSE(outside.step(1.,.181,0.,0.).braking);
 haven_planner::TerminalStop reverse;
 EXPECT_FALSE(reverse.step(1.,.14,-.3,0.).braking);
}

TEST(TerminalStop, IncompleteCaptureCanRecoverAfterPersistentQuietPoseCorrection) {
 haven_planner::TerminalStop stop;
 EXPECT_TRUE(stop.step(1.,.14,.02,0.).braking);
 EXPECT_TRUE(stop.step(1.1,.35,.02,0.).braking);
 EXPECT_TRUE(stop.step(1.4,.35,.02,0.).braking);
 auto retry=stop.step(1.61,.35,.02,0.);
 EXPECT_TRUE(retry.reacquire);EXPECT_FALSE(retry.braking);EXPECT_GT(retry.speed_cap,0.);
 EXPECT_FALSE(stop.step(1.7,.34,.02,0.).reacquire);
 haven_planner::TerminalStop rotating;rotating.step(1.,.05,.01,0.);
 EXPECT_TRUE(rotating.step(2.,.35,.01,.2).braking);
 EXPECT_TRUE(rotating.step(3.,.35,.01,.2).braking);
 haven_planner::TerminalStop noisy;noisy.step(1.,.05,.01,0.);
 noisy.step(1.1,.35,.01,0.);noisy.step(1.4,.17,.01,0.);
 EXPECT_TRUE(noisy.step(1.7,.35,.01,0.).braking);
 EXPECT_TRUE(noisy.step(2.,.35,.01,0.).braking);
 // A completed task can never be reactivated by subsequent drift.
 haven_planner::TerminalStop completed;completed.step(1.,.05,0.,0.);
 ASSERT_TRUE(completed.step(1.6,.05,0.,0.).reached);
 EXPECT_TRUE(completed.step(2.,.35,0.,0.).reached);
 EXPECT_TRUE(completed.step(3.,.35,0.,0.).reached);
}

TEST(TerminalStop, AuxiliaryPostureMustSettleBeforeCompletingButCannotReleaseCompletedHold) {
 haven_planner::TerminalStop stop;
 EXPECT_TRUE(stop.step(1.,.14,.01,0.,false).braking);
 EXPECT_FALSE(stop.step(2.,.14,.01,0.,false).reached);
 EXPECT_FALSE(stop.step(3.,.14,.01,0.,true).reached);
 EXPECT_TRUE(stop.step(3.51,.14,.01,0.,true).reached);
 EXPECT_TRUE(stop.step(4.,.3,.01,0.,false).reached);
}

TEST(HeightSafety, SurfaceBoundAvoidsWholeVoxelQuantizationButKeepsRealClearance) {
  HeightSafety s;s.top=.328;s.margin=.05;
  s.occupied={{0,0,.575}};
  EXPECT_NEAR(s.maxBaseHeight({0,0,.1722},0),.172,1e-9);
  s.ceiling_lower_bounds={.589922};
  EXPECT_GT(s.maxBaseHeight({0,0,.1722},0),.1722);
  EXPECT_NEAR(s.maxBaseHeight({0,0,.1722},0),.211922,1e-9);
  s.ceiling_lower_bounds={.52}; // genuinely low surface must still block
  EXPECT_LT(s.maxBaseHeight({0,0,.1722},0),.1722);
  s.ceiling_lower_bounds={.7}; // malformed bound above its voxel is rejected
  EXPECT_NEAR(s.maxBaseHeight({0,0,.1722},0),.172,1e-9);
  s.ceiling_lower_bounds={std::numeric_limits<double>::quiet_NaN()};
  EXPECT_NEAR(s.maxBaseHeight({0,0,.1722},0),.172,1e-9);
}

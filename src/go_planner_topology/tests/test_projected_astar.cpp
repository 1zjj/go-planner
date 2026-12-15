#include <gtest/gtest.h>
#include <algorithm>
#include "go_planner_topology/projected_astar.hpp"
#include "go_planner_topology/global_2p5d_map.hpp"
#include "go_planner_topology/terrain_fsm.hpp"
#include "go_planner_topology/deadend_escape_fsm.hpp"

TEST(ProjectedAstar, RoutesAroundOccupiedWall) {
  go_planner_topology::Grid2p5D g;g.nx=24;g.ny=20;g.resolution=.1;
  const auto n=g.nx*g.ny;g.ground_z.assign(n,0);g.observed.assign(n,1);g.occupied.assign(n,0);g.stair.assign(n,0);g.support_valid.assign(n,0);
  // The opening must exceed the dual-circle footprint diameter, not just one cell.
  for(int y=0;y<g.ny;++y)if(y<13||y>17){const auto i=g.index(12,y);g.occupied[i]=1;}
  g.observed[g.index(8,8)]=0;
  // Start/goal remain in a broad, fully observed band; obstacle wall has one gap.
  auto result=go_planner_topology::projected_astar(g,{4,4,0},{19,4,0},.18,.45,.05,.0);
  ASSERT_TRUE(result.success);ASSERT_FALSE(result.path.empty());
  EXPECT_TRUE(std::any_of(result.path.begin(),result.path.end(),[](auto p){return p.y>=14;}));
}

namespace {
go_planner_topology::Grid2p5D grid(int nx=20,int ny=12,double resolution=.1){
  go_planner_topology::Grid2p5D g;g.nx=nx;g.ny=ny;g.resolution=resolution;
  const auto n=static_cast<std::size_t>(nx)*ny;
  g.ground_z.assign(n,0.f);g.observed.assign(n,1);g.occupied.assign(n,0);
  g.stair.assign(n,0);g.support_valid.assign(n,1);return g;
}
}

TEST(ProjectedAstar, UnknownAdvisoryRoutePaysFourfoldCostWithoutChangingEvidence){
  auto g=grid();std::fill(g.observed.begin(),g.observed.end(),0);
  std::fill(g.support_valid.begin(),g.support_valid.end(),0);
  const auto before=g;
  const auto result=go_planner_topology::projected_astar(g,{2,5,0},{12,5,0},.18,.45,0.,0.);
  ASSERT_TRUE(result.success);EXPECT_NEAR(result.cost,4.,1e-6);
  EXPECT_EQ(result.unknown_path_cells,result.path.size());
  EXPECT_EQ(g.observed,before.observed);EXPECT_EQ(g.support_valid,before.support_valid);
  EXPECT_EQ(g.occupied,before.occupied);EXPECT_EQ(g.ground_z,before.ground_z);
}

TEST(ProjectedAstar, PrefersObservedDetourOverShortUnknownCorridor){
  auto g=grid();
  for(int x=5;x<=12;++x)g.observed[g.index(x,5)]=0;
  const auto result=go_planner_topology::projected_astar(g,{2,5,0},{16,5,0},.18,.45,0.,0.);
  ASSERT_TRUE(result.success);EXPECT_EQ(result.unknown_path_cells,0u);
  EXPECT_TRUE(std::any_of(result.path.begin(),result.path.end(),[](auto p){return p.y!=5;}));
}

TEST(ProjectedAstar, OccupiedBarrierRemainsHardRejectedInUnknownSpace){
  auto g=grid();std::fill(g.observed.begin(),g.observed.end(),0);
  for(int y=0;y<g.ny;++y)g.occupied[g.index(9,y)]=1;
  EXPECT_FALSE(go_planner_topology::projected_astar(g,{2,5,0},{16,5,0},.18,.45,0.,0.).success);
}

TEST(ProjectedAstar, UnknownCannotCutAnOccupiedDiagonalCorner){
  auto g=grid(3,3);std::fill(g.observed.begin(),g.observed.end(),0);
  g.occupied[g.index(1,0)]=1;g.occupied[g.index(0,1)]=1;
  EXPECT_FALSE(go_planner_topology::projected_astar(g,{0,0,0},{2,2,0},.18,.45,0.,0.).success);
}

TEST(ProjectedAstar, ExcessiveMeasuredSlopeCannotBeBypassedWithStairFlag){
  auto g=grid();
  for(int y=0;y<g.ny;++y)for(int x=9;x<g.nx;++x){
    g.ground_z[g.index(x,y)]=.08f;g.stair[g.index(x,y)]=1;
  }
  EXPECT_FALSE(go_planner_topology::projected_astar(g,{2,5,0},{16,5,0},.18,.45,0.,0.).success);
}

TEST(ProjectedAstar, ExcessiveMeasuredStepCannotBeBypassedWithStairFlag){
  auto g=grid(20,12,1.);
  for(int y=0;y<g.ny;++y)for(int x=9;x<g.nx;++x){
    g.ground_z[g.index(x,y)]=.21f;g.stair[g.index(x,y)]=1;
  }
  EXPECT_FALSE(go_planner_topology::projected_astar(g,{2,5,0},{16,5,0},.18,.45,0.,0.).success);
}

TEST(ProjectedAstar, ExplicitInvalidTerrainIsNotReinterpretedAsUnknown){
  auto g=grid();g.terrain_blocked.assign(g.nx*g.ny,0);
  for(int y=0;y<g.ny;++y){const auto i=g.index(9,y);g.support_valid[i]=0;g.terrain_blocked[i]=1;}
  EXPECT_FALSE(go_planner_topology::projected_astar(g,{2,5,0},{16,5,0},.18,.45,0.,0.).success);
}

TEST(ProjectedAstar, MissingHeightsDoNotCreateFictitiousCliffs){
  auto g=grid();
  for(int y=0;y<g.ny;++y){const auto i=g.index(9,y);g.support_valid[i]=0;
    g.observed[i]=0;g.ground_z[i]=std::numeric_limits<float>::quiet_NaN();}
  const auto result=go_planner_topology::projected_astar(g,{2,5,0},{16,5,0},.18,.45,0.,0.);
  ASSERT_TRUE(result.success);EXPECT_GT(result.unknown_path_cells,0u);
}

TEST(ProjectedAstar, FullFootprintCannotOverlapOccupiedOrBlockedTerrain){
  auto g=grid();g.occupied[g.index(6,5)]=1;
  EXPECT_FALSE(go_planner_topology::footprint_clear(g,5,5,0,.1,0.));
  g.occupied[g.index(6,5)]=0;g.terrain_blocked.assign(g.nx*g.ny,0);
  g.terrain_blocked[g.index(6,5)]=1;
  EXPECT_FALSE(go_planner_topology::footprint_clear(g,5,5,0,.1,0.));
}

TEST(ProjectedAstar, UnreachableGoalExpansionBudgetReturnsTimeoutNotPartialPath){
  auto g=grid(40,30);for(int y=0;y<g.ny;++y)g.occupied[g.index(20,y)]=1;
  const auto result=go_planner_topology::projected_astar(g,{5,15,0},{32,15,0},.18,.45,0.,0.,4.,{12,0.});
  EXPECT_FALSE(result.success);EXPECT_TRUE(result.timed_out);EXPECT_TRUE(result.path.empty());
  EXPECT_EQ(result.status,go_planner_topology::AstarStatus::TIMEOUT);
  EXPECT_EQ(result.expanded_nodes,12u);EXPECT_GT(result.footprint_cache_hits,0u);
  EXPECT_GT(result.compute_ms,0.);
}

TEST(ProjectedAstar, UnreachableGoalWallClockBudgetIsExplicit){
  auto g=grid(200,200);for(int y=0;y<g.ny;++y)g.occupied[g.index(100,y)]=1;
  // A tiny but positive budget deterministically expires during allocation /
  // setup and must never leak an uncertified partial path.
  const auto result=go_planner_topology::projected_astar(g,{25,100,0},{175,100,0},
      go_planner_topology::AstarBudget{0,.000001});
  EXPECT_FALSE(result.success);EXPECT_TRUE(result.timed_out);EXPECT_TRUE(result.path.empty());
  EXPECT_EQ(result.status,go_planner_topology::AstarStatus::TIMEOUT);
}

TEST(ProjectedAstar, BlockedGoalReportsNoPathWithoutExhaustiveSearch){
  auto g=grid();g.occupied[g.index(16,5)]=1;
  const auto result=go_planner_topology::projected_astar(g,{2,5,0},{16,5,0},.18,.45,0.,0.,4.,{2,20.});
  EXPECT_FALSE(result.success);EXPECT_FALSE(result.timed_out);EXPECT_TRUE(result.path.empty());
  EXPECT_EQ(result.status,go_planner_topology::AstarStatus::NO_PATH);
  EXPECT_EQ(result.expanded_nodes,0u);
}

TEST(ProjectedAstar, BoundedSuccessfulSearchRetainsEvidenceAndMemoization){
  auto g=grid();const auto before=g;
  const auto result=go_planner_topology::projected_astar(g,{2,5,0},{10,5,0},.18,.45,0.,0.,4.,{100,1000.});
  ASSERT_TRUE(result.success);EXPECT_FALSE(result.timed_out);
  EXPECT_EQ(result.status,go_planner_topology::AstarStatus::SUCCESS);
  EXPECT_GT(result.footprint_cache_hits,0u);
  EXPECT_LE(result.footprint_evaluations,static_cast<std::size_t>(g.nx)*g.ny*16);
  EXPECT_EQ(g.observed,before.observed);EXPECT_EQ(g.occupied,before.occupied);
}

TEST(ProjectedAstar, SupportOnlyRegionMayGuideButDoesNotBecomeObservedFree){
  go_planner_topology::Grid2p5D g;g.nx=32;g.ny=24;g.resolution=.1;
  const auto n=static_cast<std::size_t>(g.nx)*g.ny;g.ground_z.assign(n,0.f);
  g.observed.assign(n,0);g.occupied.assign(n,0);g.stair.assign(n,0);g.support_valid.assign(n,1);
  const auto result=go_planner_topology::projected_astar(g,{4,10,0},{25,10,0},.18,.45,.05,0.);
  EXPECT_TRUE(result.success);
  EXPECT_TRUE(std::all_of(g.observed.begin(),g.observed.end(),[](std::uint8_t value){return value==0;}));
}

TEST(TerrainFsm, UsesEntryAndExitHysteresis) {
  go_planner_topology::TerrainFsm f;
  using M=go_planner_topology::TerrainMode;
  EXPECT_EQ(f.update(0.,.25,true),M::FLAT);
  EXPECT_EQ(f.update(.21,.25,true),M::STAIR);
  EXPECT_EQ(f.update(.3,.05,false),M::STAIR);
  EXPECT_EQ(f.update(.71,.05,false),M::FLAT);
}

int main(int argc,char** argv){
  testing::InitGoogleTest(&argc,argv);
  return RUN_ALL_TESTS();
}

TEST(DeadendEscape, RequiresVerifiedBacktrackAndCompactPosture) {
  go_planner_topology::DeadendEscapeFsm f;
  using S=go_planner_topology::EscapeState;
  EXPECT_EQ(f.trigger(false,true),S::FIND_BACKTRACK);
  EXPECT_EQ(f.direction_found(true),S::BACKTRACK);
  EXPECT_EQ(f.backtrack_done(true),S::COMPACT_TURN);
  EXPECT_EQ(f.posture_compact(true),S::REPLAN);
  EXPECT_EQ(f.reset(),S::IDLE);
}

TEST(Global2p5dMap, CenteredAstarRoutesAroundWallAndRespectsTabuWithTtlDecay) {
  go_planner_topology::Global2p5dMap::Config cfg;
  cfg.nx = 120; cfg.ny = 120; cfg.resolution = 0.10;
  go_planner_topology::Global2p5dMap gmap(cfg);
  gmap.initializeOrigin(0.0, 0.0);
  for (int y = 0; y < cfg.ny; ++y) {
    for (int x = 0; x < cfg.nx; ++x) {
      gmap.setSupportCell(x, y, 0.0f);
    }
  }
  int wx0 = 0, wy0 = 0, wy1 = 0;
  ASSERT_TRUE(gmap.worldToGrid(0.0, -2.0, wx0, wy0));
  ASSERT_TRUE(gmap.worldToGrid(0.0,  2.0, wx0, wy1));
  for (int y = wy0; y <= wy1; ++y) {
    gmap.setObstacleCell(wx0, y, true);
  }
  gmap.recomputeFullEdt();

  const auto res1 = gmap.plan(-3.0, 0.2, 3.0, 0.2, 0.0, 10.0, 25.0);
  ASSERT_TRUE(res1.success);
  EXPECT_GT(res1.world_path.size(), 20u);
  double max_y_1 = -1e9;
  for (const auto& pt : res1.world_path) {
    max_y_1 = std::max(max_y_1, pt[1]);
    int gx = 0, gy = 0;
    ASSERT_TRUE(gmap.worldToGrid(pt[0], pt[1], gx, gy));
    EXPECT_GE(static_cast<int>(gmap.clearanceCm(gx, gy)), 30);
  }
  EXPECT_GT(max_y_1, 2.3);

  gmap.addTabu(0.0, 2.7, 1.5, 45.0, 10.0, 25.0f);
  const auto res2 = gmap.plan(-3.0, 0.2, 3.0, 0.2, 0.0, 11.0, 25.0);
  ASSERT_TRUE(res2.success);
  double min_y_2 = 1e9;
  for (const auto& pt : res2.world_path) min_y_2 = std::min(min_y_2, pt[1]);
  EXPECT_LT(min_y_2, -2.3);

  gmap.decayTabu(60.0);
  int tx = 0, ty = 0;
  ASSERT_TRUE(gmap.worldToGrid(0.0, 2.7, tx, ty));
  EXPECT_FLOAT_EQ(gmap.tabuPenalty(tx, ty), 0.0f);
  const auto res3 = gmap.plan(-3.0, 0.2, 3.0, 0.2, 0.0, 60.0, 25.0);
  ASSERT_TRUE(res3.success);
  double max_y_3 = -1e9;
  for (const auto& pt : res3.world_path) max_y_3 = std::max(max_y_3, pt[1]);
  EXPECT_GT(max_y_3, 2.3);

  const auto la = go_planner_topology::Global2p5dMap::extractLookahead(res3.world_path, -3.0, 0.2, 2.0);
  EXPECT_TRUE(la.valid);
  EXPECT_GT(std::hypot(la.x - (-3.0), la.y - 0.2), 1.5);
}

TEST(Global2p5dMap, SafeLookaheadStopsBeforeLShapedCornerAndNeverCutsWall) {
  go_planner_topology::Global2p5dMap::Config cfg;
  cfg.nx = 120; cfg.ny = 120; cfg.resolution = 0.10;
  go_planner_topology::Global2p5dMap gmap(cfg);
  gmap.initializeOrigin(0.0, 0.0);
  for (int y = 0; y < cfg.ny; ++y) {
    for (int x = 0; x < cfg.nx; ++x) {
      gmap.setSupportCell(x, y, 0.0f);
    }
  }
  // Build an L-shaped corridor: Eastbound along y in [-0.7, 0.5], turning 90 deg North
  // along x in [0.5, 1.7]. Fill inner corner quadrant x <= 0.4, y >= 0.6 with a solid wall.
  for (int y = 0; y < cfg.ny; ++y) {
    for (int x = 0; x < cfg.nx; ++x) {
      double wx = 0.0, wy = 0.0;
      gmap.gridToWorld(x, y, wx, wy);
      if (wx <= 0.40 && wy >= 0.60) {
        gmap.setObstacleCell(x, y, true);
      }
    }
  }
  gmap.recomputeFullEdt();

  const auto res = gmap.plan(-1.5, 0.0, 1.1, 2.5, 0.0, 10.0, 25.0);
  ASSERT_TRUE(res.success);
  ASSERT_GT(res.world_path.size(), 25u);

  // Robot approaching the L-corner at (-0.2, 0.0): safe lookahead must stop before
  // cutting across the inner corner wall and must pass isSegmentClear.
  const auto la = gmap.extractSafeLookahead(res.world_path, -0.2, 0.0, 1, 0.28f);
  ASSERT_TRUE(la.valid);
  EXPECT_TRUE(gmap.isSegmentClear(-0.2, 0.0, la.x, la.y, 0.28f));
  EXPECT_LE(la.y, 0.85);
  EXPECT_GT(la.x, -0.1);

  // Spatial hysteresis (< 0.12 m): tiny robot motion keeps the exact same lookahead point.
  const auto la_hyst = gmap.extractSafeLookahead(res.world_path, -0.18, 0.0, 1, 0.28f);
  ASSERT_TRUE(la_hyst.valid);
  EXPECT_NEAR(la_hyst.x, la.x, 1e-6);
  EXPECT_NEAR(la_hyst.y, la.y, 1e-6);
}

TEST(Global2p5dMap, SafeLookaheadRejectsNonStairPlatformElevationJump) {
  go_planner_topology::Global2p5dMap::Config cfg;
  cfg.nx = 100; cfg.ny = 100; cfg.resolution = 0.10;
  go_planner_topology::Global2p5dMap gmap(cfg);
  gmap.initializeOrigin(0.0, 0.0);
  for (int y = 0; y < cfg.ny; ++y) {
    for (int x = 0; x < cfg.nx; ++x) {
      double wx = 0.0, wy = 0.0;
      gmap.gridToWorld(x, y, wx, wy);
      // Ground floor (y < 0.0) at z = 0.0 m; adjacent upper platform (y >= 0.0) at z = +0.48 m, stair = false.
      gmap.setSupportCell(x, y, (wy >= 0.0) ? 0.48f : 0.0f, false);
    }
  }
  gmap.recomputeFullEdt();

  // Construct a synthetic path crossing from 1st floor (y = -0.6) onto 2nd floor (y = +0.6).
  std::vector<std::array<double, 3>> path;
  for (int i = 0; i <= 12; ++i) {
    const double y = -0.6 + 0.1 * i;
    path.push_back({{0.0, y, (y >= 0.0) ? 0.48 : 0.0}});
  }
  const auto la = gmap.extractSafeLookahead(path, 0.0, -0.6, 1, 0.28f);
  ASSERT_TRUE(la.valid);
  EXPECT_LT(la.y, 0.0);
  EXPECT_LE(std::fabs(la.z - 0.0), 0.16);
  EXPECT_FALSE(gmap.isSegmentClear(0.0, -0.6, 0.0, 0.4, 0.28f));
}

TEST(Global2p5dMap, SafeLookaheadNeverShortcutsAcrossTabuZone) {
  go_planner_topology::Global2p5dMap::Config cfg;
  cfg.nx = 120; cfg.ny = 120; cfg.resolution = 0.10;
  go_planner_topology::Global2p5dMap gmap(cfg);
  gmap.initializeOrigin(0.0, 0.0);
  for (int y = 0; y < cfg.ny; ++y) {
    for (int x = 0; x < cfg.nx; ++x) {
      gmap.setSupportCell(x, y, 0.0f);
    }
  }
  gmap.recomputeFullEdt();
  // Write a 0.8 m radius Tabu zone directly between start (-1.3, 0.0) and goal (1.5, 0.0).
  gmap.addTabu(0.0, 0.0, 0.8, 45.0, 10.0, 8.0f);

  const auto res = gmap.plan(-1.3, 0.0, 1.5, 0.0, 0.0, 10.5, 25.0);
  ASSERT_TRUE(res.success);
  ASSERT_GT(res.world_path.size(), 15u);

  const auto la = gmap.extractSafeLookahead(res.world_path, -1.3, 0.0, 1, 0.28f);
  ASSERT_TRUE(la.valid);
  EXPECT_TRUE(gmap.isSegmentClear(-1.3, 0.0, la.x, la.y, 0.28f));

  // Verify no point along the straight segment from start to lookahead enters the Tabu zone.
  const double dist = std::hypot(la.x - (-1.3), la.y - 0.0);
  const int steps = std::max(1, static_cast<int>(std::ceil(dist / 0.05)));
  for (int k = 1; k <= steps; ++k) {
    const double frac = static_cast<double>(k) / static_cast<double>(steps);
    const double px = -1.3 + frac * (la.x - (-1.3));
    const double py = 0.0 + frac * (la.y - 0.0);
    int gx = 0, gy = 0;
    ASSERT_TRUE(gmap.worldToGrid(px, py, gx, gy));
    EXPECT_LE(gmap.tabuPenalty(gx, gy), 0.5f);
  }
}

TEST(Global2p5dMap, ShortRangeGoalSnapsToSupportZInsteadOfZero) {
  go_planner_topology::Global2p5dMap::Config cfg;
  cfg.nx = 80; cfg.ny = 80; cfg.resolution = 0.10;
  go_planner_topology::Global2p5dMap gmap(cfg);
  gmap.initializeOrigin(0.0, 0.0);
  for (int y = 0; y < cfg.ny; ++y) {
    for (int x = 0; x < cfg.nx; ++x) {
      double wx = 0.0, wy = 0.0;
      gmap.gridToWorld(x, y, wx, wy);
      if (wx < 1.5) {
        gmap.setSupportCell(x, y, -0.392f, false);
      } else if (wx > 2.0) {
        gmap.setSupportCell(x, y, 0.410f, false);
      }
    }
  }
  gmap.recomputeFullEdt();

  // Short-range (< 1.4 m) goal on 1st floor where RViz 2D Nav Goal supplies goal.z = 0.0.
  const auto res = gmap.plan(0.0, 0.0, 0.8, 0.0, -0.392, 10.0, 25.0);
  ASSERT_TRUE(res.success);
  const auto la = gmap.extractSafeLookahead(res.world_path, 0.0, 0.0, 1, 0.28f);
  ASSERT_TRUE(la.valid);
  EXPECT_TRUE(la.reached_path_end);
  double global_z = 0.0;
  ASSERT_TRUE(gmap.querySupportZ(0.8, 0.0, global_z));
  EXPECT_NEAR(global_z, -0.392, 1e-4);

  const double resolved_local = go_planner_topology::Global2p5dMap::resolveGoalSupportZ(
      true, -0.392, true, global_z, -0.392);
  EXPECT_NEAR(resolved_local, -0.392, 1e-4);

  // Upper floor goal with local missing -> snaps to global support_z (+0.410), never 0.0.
  double upper_z = 0.0;
  ASSERT_TRUE(gmap.querySupportZ(2.5, 0.0, upper_z));
  const double resolved_upper = go_planner_topology::Global2p5dMap::resolveGoalSupportZ(
      false, 0.0, true, upper_z, -0.392);
  EXPECT_NEAR(resolved_upper, 0.410, 1e-4);

  // Unknown void at x = 1.75 -> falls back to start.support_z (-0.392), never 0.0.
  double void_z = 0.0;
  EXPECT_FALSE(gmap.querySupportZ(1.75, 0.0, void_z));
  const double resolved_fallback = go_planner_topology::Global2p5dMap::resolveGoalSupportZ(
      false, 0.0, false, void_z, -0.392);
  EXPECT_NEAR(resolved_fallback, -0.392, 1e-4);
}

TEST(DeadendEscape, PoseHistoryPurifiedAndInPlaceTurnKeepsWarmStart) {
  using S = go_planner_topology::EscapeState;
  // Pose history records ONLY in IDLE with >= 0.12 m spacing; never in BACKTRACK or COMPACT_TURN.
  EXPECT_TRUE(go_planner_topology::shouldRecordPoseHistory(S::IDLE, false, 0.0, 0.0, 0.0, 0.0, 0.12));
  EXPECT_FALSE(go_planner_topology::shouldRecordPoseHistory(S::IDLE, true, 0.08, 0.0, 0.0, 0.0, 0.12));
  EXPECT_TRUE(go_planner_topology::shouldRecordPoseHistory(S::IDLE, true, 0.13, 0.0, 0.0, 0.0, 0.12));
  EXPECT_FALSE(go_planner_topology::shouldRecordPoseHistory(S::FIND_BACKTRACK, true, 1.0, 0.0, 0.0, 0.0, 0.12));
  EXPECT_FALSE(go_planner_topology::shouldRecordPoseHistory(S::BACKTRACK, true, 1.0, 0.0, 0.0, 0.0, 0.12));
  EXPECT_FALSE(go_planner_topology::shouldRecordPoseHistory(S::COMPACT_TURN, true, 1.0, 0.0, 0.0, 0.0, 0.12));

  // Warm-start jump guard must NEVER reset during in_place_turn_active_, and outside
  // in-place turning resets only when solver_goal jumps > 0.65 m.
  EXPECT_FALSE(go_planner_topology::shouldResetWarmStartForSubgoalJump(true, true, 1.5, 0.0, 0.0, 0.0, 0.65));
  EXPECT_FALSE(go_planner_topology::shouldResetWarmStartForSubgoalJump(false, true, 0.60, 0.0, 0.0, 0.0, 0.65));
  EXPECT_TRUE(go_planner_topology::shouldResetWarmStartForSubgoalJump(false, true, 0.70, 0.0, 0.0, 0.0, 0.65));
}

TEST(Global2p5dMap, NarrowCorridorLookaheadFloorAndTabuAntiSelfSeal) {
  go_planner_topology::Global2p5dMap::Config cfg;
  cfg.nx = 120; cfg.ny = 120; cfg.resolution = 0.10;
  go_planner_topology::Global2p5dMap gmap(cfg);
  gmap.initializeOrigin(0.0, 0.0);
  for (int y = 0; y < cfg.ny; ++y) {
    for (int x = 0; x < cfg.nx; ++x) {
      double wx = 0.0, wy = 0.0;
      gmap.gridToWorld(x, y, wx, wy);
      gmap.setSupportCell(x, y, 0.0f);
      // Narrow 0.80 m corridor (y in [-0.4, 0.4], local clearance ~0.35-0.40 m < 0.45 m)
      // turning sharply North at x = 0.65 m.
      if (wx < 0.65 && std::fabs(wy) >= 0.42) {
        gmap.setObstacleCell(x, y, true);
      } else if (wx >= 0.65 && (wy <= -0.42 || wx >= 1.55)) {
        gmap.setObstacleCell(x, y, true);
      }
    }
  }
  gmap.recomputeFullEdt();
  const auto res = gmap.plan(-1.0, 0.0, 1.1, 2.0, 0.0, 10.0, 25.0);
  ASSERT_TRUE(res.success);

  // In narrow corridor (clearance_2d < 0.45 m), lookahead distance must stay >= 0.55 m
  // and forward corridor width w_ahead_m reports the narrow section ahead.
  const auto la = gmap.extractSafeLookahead(res.world_path, -0.2, 0.0, 1, 0.28f);
  ASSERT_TRUE(la.valid);
  EXPECT_LT(la.local_clearance_2d_m, 0.45);
  EXPECT_LT(la.w_ahead_m, 0.45);
  EXPECT_GE(std::hypot(la.x - (-0.2), la.y - 0.0), 0.50);

  // Anti-self-sealing 60 s Tabu protection:
  //   1st trigger: 0.80 m / 45 s
  //   2nd trigger within 1.0 m in 60 s (e.g. +25 s later): shrinks to 0.60 m / 30 s
  //   3rd trigger within 1.0 m in 60 s (e.g. +50 s later): shrinks to 0.45 m / 15 s
  gmap.addTabu(0.0, 0.0, 0.8, 45.0, 10.0, 8.0f);
  EXPECT_NEAR(gmap.lastTabuRadius(), 0.80, 1e-6);
  EXPECT_NEAR(gmap.lastTabuTtl(), 45.0, 1e-6);
  gmap.addTabu(0.3, 0.0, 0.8, 45.0, 35.0, 8.0f);
  EXPECT_NEAR(gmap.lastTabuRadius(), 0.60, 1e-6);
  EXPECT_NEAR(gmap.lastTabuTtl(), 30.0, 1e-6);
  gmap.addTabu(0.4, 0.1, 0.8, 45.0, 60.0, 8.0f);
  EXPECT_NEAR(gmap.lastTabuRadius(), 0.45, 1e-6);
  EXPECT_NEAR(gmap.lastTabuTtl(), 15.0, 1e-6);
}

TEST(DeadendEscape, BacktrackHistoryTrimOverheadGateAndWholeBodyWatchdog) {
  // 1. Consumed pose_history_ tail trimming prevents re-pulling into retreated corridor.
  std::deque<std::array<double, 3>> hist;
  for (int i = 0; i < 6; ++i) hist.push_back({{0.2 * i, 0.0, 0.0}});
  go_planner_topology::trimConsumedPoseHistory(hist, 3);
  ASSERT_EQ(hist.size(), 3u);
  EXPECT_NEAR(hist.back()[0], 0.4, 1e-6);

  // 2. Overhead clearance gate blocks 1.82 m vertical rod under low beam [z_base+0.80, z_base+1.95]
  //    within r_xy <= 0.35 m, while ignoring narrow-gate side walls at y = 0.50 m.
  const std::vector<std::array<float, 3>> side_wall_only = {{{0.0f, 0.50f, 1.10f}}};
  EXPECT_TRUE(go_planner_topology::isOverheadClear(0.0, 0.0, 0.0, side_wall_only, 0.35));
  const std::vector<std::array<float, 3>> low_beam = {{{0.10f, 0.05f, 0.95f}}};
  EXPECT_FALSE(go_planner_topology::isOverheadClear(0.0, 0.0, 0.0, low_beam, 0.35));

  // 3. Continuous heading modulation & arm-error base scaling.
  EXPECT_NEAR(go_planner_topology::continuousHeadingVxScale(0.0), 1.0, 1e-6);
  EXPECT_NEAR(go_planner_topology::continuousHeadingVxScale(M_PI / 3.0), std::pow(0.5, 1.5), 1e-6);
  EXPECT_NEAR(go_planner_topology::continuousHeadingVxScale(M_PI / 2.0), 0.0, 1e-6);
  EXPECT_NEAR(go_planner_topology::armConvergenceBaseScale(true, 0.20), 1.0, 1e-6);
  EXPECT_NEAR(go_planner_topology::armConvergenceBaseScale(true, 1.00), 0.5, 1e-6);
  EXPECT_NEAR(go_planner_topology::armConvergenceBaseScale(true, 2.00), 0.3, 1e-6);

  // 4. Whole-body net-progress watchdog: arm convergence resets 1.5 s window, dynamic obstacle
  //    freezes timer, and physics T_max caps prolonged arm-only stalling.
  go_planner_topology::WholeBodyProgressWatchdog wd;
  go_planner_topology::WholeBodyWatchdogInput in;
  in.now_s = 10.0; in.stowing_arm = true; in.arm_max_err_rad = 1.50; in.max_arm_vel_rad_s = 0.75;
  EXPECT_FALSE(wd.update(in));  // T_max = (1.5/0.75)*1.5 + 0.5 = 3.5 s
  // At t = 11.2 s (< 1.5 s), arm error shrinks by 0.30 rad (>= 0.15 rad) -> window resets!
  in.now_s = 11.2; in.arm_max_err_rad = 1.20;
  EXPECT_FALSE(wd.update(in));
  // At t = 12.4 s (elapsed 1.2 s since arm progress, 2.4 s < T_max=3.5 s) -> still progressing!
  in.now_s = 12.4; in.arm_max_err_rad = 0.90;
  EXPECT_FALSE(wd.update(in));
  // Dynamic obstacle blocks ahead for 5 s -> watchdog MUST freeze and never trigger!
  in.dynamic_blocking = true;
  for (double t = 13.0; t <= 18.0; t += 1.0) {
    in.now_s = t;
    EXPECT_FALSE(wd.update(in));
  }
  // Dynamic clears at t = 19.0 s: frozen elapsed episode is 3.0 s (< T_max=3.5 s),
  // window is 0.6 s (< 1.5 s) -> still running!
  in.dynamic_blocking = false;
  in.now_s = 19.0;
  EXPECT_FALSE(wd.update(in));
  // At t = 19.6 s: episode elapsed reaches 3.6 s (>= T_max=3.5 s) even while window
  // is 1.2 s (< 3.0 s) -> physics T_max hard cap triggers!
  in.now_s = 19.6;
  EXPECT_TRUE(wd.update(in));
}

TEST(DeadendEscape, NarrowCorridorThresholdStartupGraceAndSpeedScaledWatchdog) {
  // 1. Narrow-ahead threshold raised to 0.65 m covers 1.05 m gate_9 (0.525 m half-width).
  EXPECT_NEAR(go_planner_topology::kNarrowCorridorAheadThresholdM, 0.65, 1e-9);
  EXPECT_TRUE(go_planner_topology::isNarrowCorridorAhead(0.54, 0.80));
  EXPECT_TRUE(go_planner_topology::isNarrowCorridorAhead(0.80, 0.60));
  EXPECT_FALSE(go_planner_topology::isNarrowCorridorAhead(0.75, 0.80));
  EXPECT_NEAR(go_planner_topology::kGoalStartupGraceS, 2.5, 1e-9);

  // 2. Startup grace (2.5 s) blocks watchdog & resets anchor; flat window is 3.0 s.
  go_planner_topology::WholeBodyProgressWatchdog wd;
  go_planner_topology::WholeBodyWatchdogInput in;
  in.now_s = 10.0;
  in.in_startup_grace = true;
  EXPECT_FALSE(wd.update(in));
  in.now_s = 12.4;  // Still inside 2.5 s grace -> must not trigger.
  EXPECT_FALSE(wd.update(in));
  in.in_startup_grace = false;
  in.now_s = 12.5;  // Grace ends -> watchdog initializes here.
  EXPECT_FALSE(wd.update(in));
  in.now_s = 15.0;  // +2.5 s (< 3.0 s flat window) -> must not trigger.
  EXPECT_FALSE(wd.update(in));
  in.now_s = 15.6;  // +3.1 s (>= 3.0 s flat window) -> triggers!
  EXPECT_TRUE(wd.update(in));

  // 3. Speed-scaled flat window: when vx_scale * arm_scale < 0.60, extends up to 4.5 s.
  EXPECT_NEAR(go_planner_topology::WholeBodyProgressWatchdog::flatWindowLimitS(0.80), 3.0, 1e-6);
  EXPECT_NEAR(go_planner_topology::WholeBodyProgressWatchdog::flatWindowLimitS(0.40), 4.5, 1e-6);
  EXPECT_NEAR(go_planner_topology::WholeBodyProgressWatchdog::flatWindowLimitS(0.20), 4.5, 1e-6);
  wd.reset();
  in.now_s = 20.0;
  in.speed_scale = 0.40;
  EXPECT_FALSE(wd.update(in));
  in.now_s = 23.8;  // +3.8 s (< 4.5 s speed-scaled window) -> must not trigger!
  EXPECT_FALSE(wd.update(in));
  in.now_s = 24.6;  // +4.6 s (>= 4.5 s) -> triggers!
  EXPECT_TRUE(wd.update(in));
}

TEST(Global2p5dMap, UnknownMultiplierSixPointFiveAndNoHysteresisDiscountOnUnobserved) {
  go_planner_topology::Global2p5dMap::Config defaults;
  EXPECT_NEAR(defaults.unknown_cost_multiplier, 6.5, 1e-6);

  // Unobserved map: planning twice consecutively MUST NOT discount unobserved cells by 0.88x.
  go_planner_topology::Global2p5dMap::Config cfg;
  cfg.nx = 80; cfg.ny = 80; cfg.resolution = 0.10;
  go_planner_topology::Global2p5dMap umap(cfg);
  umap.initializeOrigin(0.0, 0.0);
  const auto u1 = umap.plan(-1.0, 0.0, 1.0, 0.0, 0.0, 10.0, 25.0);
  ASSERT_TRUE(u1.success);
  EXPECT_NEAR(u1.cost, 2.0 * 6.5, 0.25);
  const auto u2 = umap.plan(-1.0, 0.0, 1.0, 0.0, 0.0, 10.2, 25.0);
  ASSERT_TRUE(u2.success);
  EXPECT_NEAR(u2.cost, u1.cost, 1e-6);

  // Observed map: planning twice consecutively DOES apply the 0.88x hysteresis discount.
  go_planner_topology::Global2p5dMap omap(cfg);
  omap.initializeOrigin(0.0, 0.0);
  for (int y = 0; y < cfg.ny; ++y) {
    for (int x = 0; x < cfg.nx; ++x) omap.setSupportCell(x, y, 0.0f);
  }
  const auto o1 = omap.plan(-1.0, 0.0, 1.0, 0.0, 0.0, 10.0, 25.0);
  ASSERT_TRUE(o1.success);
  const auto o2 = omap.plan(-1.0, 0.0, 1.0, 0.0, 0.0, 10.2, 25.0);
  ASSERT_TRUE(o2.success);
  EXPECT_NEAR(o2.cost, 0.88 * o1.cost, 1e-4);
}

TEST(Global2p5dMap, StairRisersPassOnTenCmGridAndMidStairRoutesStraightUpInsteadOfDetouring) {
  go_planner_topology::Global2p5dMap::Config cfg;
  cfg.nx = 120; cfg.ny = 120; cfg.resolution = 0.10;
  go_planner_topology::Global2p5dMap gmap(cfg);
  gmap.initializeOrigin(2.0, 0.0);

  // Build observed lower floor (x in [-1.5, 0.0], y in [-1.5, 1.5], z=0.0),
  // 8-step 1.45 m wide staircase (x in [0.0, 2.8], y in [-0.7, 0.7], rise 0.06 m / tread 0.35 m),
  // stair railings at y = +-0.8 m, and observed +0.48 m upper platform (x in [2.8, 5.0]).
  // Leave y > +1.0 m completely unobserved (matching left outside-railing unknown space).
  for (int gy = 0; gy < cfg.ny; ++gy) {
    for (int gx = 0; gx < cfg.nx; ++gx) {
      double wx = 0.0, wy = 0.0;
      gmap.gridToWorld(gx, gy, wx, wy);
      if (wx >= -1.5 && wx < 0.0 && wy >= -1.2 && wy <= 1.2) {
        gmap.setSupportCell(gx, gy, 0.0f, false);
      } else if (wx >= 0.0 && wx < 2.8 && wy >= -0.70 && wy <= 0.70) {
        const int step_idx = std::min(7, static_cast<int>(wx / 0.35));
        gmap.setSupportCell(gx, gy, static_cast<float>((step_idx + 1) * 0.06), true);
      } else if (wx >= 0.0 && wx < 2.8 && (std::fabs(wy - 0.80) < 0.11 || std::fabs(wy + 0.80) < 0.11)) {
        gmap.setObstacleCell(gx, gy, true);
      } else if (wx >= 2.8 && wx <= 5.0 && wy >= -0.70 && wy <= 2.2) {
        gmap.setSupportCell(gx, gy, 0.48f, false);
      }
    }
  }
  // Seed a historical false-wall occupancy across mid/upper stairs, then verify
  // fuseLocalGrid clears it once confirmed as stair/valid obstacle-free support.
  int fx0 = 0, fy0 = 0, fy1 = 0;
  ASSERT_TRUE(gmap.worldToGrid(1.45, -0.60, fx0, fy0));
  ASSERT_TRUE(gmap.worldToGrid(1.45,  0.60, fx0, fy1));
  for (int y = fy0; y <= fy1; ++y) gmap.setObstacleCell(fx0, y, true);
  gmap.recomputeFullEdt();

  // Fuse a 20x20 @ 0.05 m (1.0 m x 1.0 m) local obstacle-free stair slice over x in [1.0, 2.0].
  const int lnx = 20, lny = 20;
  std::vector<std::uint8_t> lobs(lnx * lny, 1), locc(lnx * lny, 0);
  std::vector<std::uint8_t> lsv(lnx * lny, 1), lsm(lnx * lny, 1), lstair(lnx * lny, 1);
  std::vector<float> lsz(lnx * lny, 0.24f);
  for (int ly = 0; ly < lny; ++ly) {
    for (int lx = 0; lx < lnx; ++lx) {
      const double wx = 1.0 + (lx + 0.5) * 0.05;
      const int step_idx = std::min(7, static_cast<int>(wx / 0.35));
      lsz[ly * lnx + lx] = static_cast<float>((step_idx + 1) * 0.06);
    }
  }
  gmap.fuseLocalGrid(lnx, lny, 0.05, 1.0, -0.50, lobs, locc, lsz, lsv, lsm, lstair);

  // Plan from mid-stairs (x=1.0, y=0.0) to upper platform (x=3.8, y=1.0):
  // MUST advance straight up the stairs (never backtrack x < 0.8 or detour y > 1.2)!
  const auto res = gmap.plan(1.0, 0.0, 3.8, 1.0, 0.18, 10.0, 25.0);
  ASSERT_TRUE(res.success);
  ASSERT_GT(res.world_path.size(), 15u);
  double min_x = 1e9, max_y_before_top = -1e9;
  for (const auto& pt : res.world_path) {
    min_x = std::min(min_x, pt[0]);
    if (pt[0] < 2.7) max_y_before_top = std::max(max_y_before_top, pt[1]);
  }
  EXPECT_GE(min_x, 0.85);            // Never backtracks down the stairs!
  EXPECT_LE(max_y_before_top, 0.60); // Stays inside the staircase, never detours into left unknown!
}

TEST(Global2p5dMap, SafeLookaheadNeverSelfStallsBelowThirtyFiveCmAtTabuRim) {
  go_planner_topology::Global2p5dMap::Config cfg;
  cfg.nx = 120; cfg.ny = 120; cfg.resolution = 0.10;
  go_planner_topology::Global2p5dMap gmap(cfg);
  gmap.initializeOrigin(0.0, 0.0);
  // Build a narrow 1.4 m corridor along X (walls at y = +-0.75 m) so Global A*
  // must route through a soft-cost Tabu circle placed directly ahead of the robot.
  for (int gy = 0; gy < cfg.ny; ++gy) {
    for (int gx = 0; gx < cfg.nx; ++gx) {
      double wx = 0.0, wy = 0.0;
      gmap.gridToWorld(gx, gy, wx, wy);
      if (std::fabs(wy) >= 0.70) {
        gmap.setObstacleCell(gx, gy, true);
      } else {
        gmap.setSupportCell(gx, gy, 0.0f);
      }
    }
  }
  gmap.recomputeFullEdt();
  // Robot sits at (-0.62, 0.0), just 0.02 m outside the west rim of a r=0.60 m Tabu circle at (0.0, 0.0).
  gmap.addTabu(0.0, 0.0, 0.60, 45.0, 10.0, 4.0f);
  const auto res = gmap.plan(-0.62, 0.0, 1.50, 0.0, 0.0, 10.5, 25.0);
  ASSERT_TRUE(res.success);
  ASSERT_GT(res.world_path.size(), 15u);

  const auto la = gmap.extractSafeLookahead(res.world_path, -0.62, 0.0, 1, 0.28f);
  ASSERT_TRUE(la.valid);
  // Must NOT prematurely break at i == best_idx (~0.02 m away) and stall in place.
  EXPECT_GE(std::hypot(la.x - (-0.62), la.y - 0.0), 0.50);
}

TEST(DeadendEscape, OverheadClearDetectsSixtyCmLateralCrossbeamWithDefaultRadius) {
  // Default radius_xy = 0.85 m catches a 0.60 m lateral overhanging beam (and 0.95-1.15 m
  // low crossbeams at z_base + 0.55 m), while points beyond 0.85 m remain clear.
  const std::vector<std::array<float, 3>> lateral_beam = {{{0.60f, 0.0f, 0.55f}}};
  EXPECT_FALSE(go_planner_topology::isOverheadClear(0.0, 0.0, 0.0, lateral_beam));
  const std::vector<std::array<float, 3>> lateral_beam_y = {{{0.0f, 0.60f, 0.95f}}};
  EXPECT_FALSE(go_planner_topology::isOverheadClear(0.0, 0.0, 0.0, lateral_beam_y));
  const std::vector<std::array<float, 3>> far_beam = {{{0.95f, 0.0f, 0.95f}}};
  EXPECT_TRUE(go_planner_topology::isOverheadClear(0.0, 0.0, 0.0, far_beam));
}

TEST(DeadendEscape, InPlacePostureAdjustTakesPriorityBeforeBacktrack) {
  go_planner_topology::DeadendEscapeFsm f;
  using S = go_planner_topology::EscapeState;
  // When prefer_in_place_first=true, stalling enters IN_PLACE_ADJUST rather than FIND_BACKTRACK.
  EXPECT_EQ(f.trigger(true, true, true), S::IN_PLACE_ADJUST);
  // Early recovery returns directly to IDLE with zero reversing.
  EXPECT_EQ(f.in_place_resolved(true), S::IDLE);
  // Only when in-place adjustment times out does it escalate to FIND_BACKTRACK -> BACKTRACK.
  EXPECT_EQ(f.trigger(false, true, true), S::IN_PLACE_ADJUST);
  EXPECT_EQ(f.in_place_resolved(false), S::FIND_BACKTRACK);
  EXPECT_EQ(f.direction_found(true), S::BACKTRACK);
}

TEST(DeadendEscape, BacktrackBudgetCapsSingleAndCumulativeReverseUntilForwardProgress) {
  go_planner_topology::BacktrackBudget b;
  EXPECT_NEAR(b.remainingForNextRound(), 0.45, 1e-6);
  EXPECT_TRUE(b.canBacktrack());

  // Round 1 uses single-round cap (0.45 m).
  b.recordBacktrackDistance(0.45);
  EXPECT_NEAR(b.cumulative_used_m, 0.45, 1e-6);
  EXPECT_NEAR(b.remainingForNextRound(), 0.35, 1e-6);  // 0.80 - 0.45 = 0.35 m
  EXPECT_TRUE(b.canBacktrack());

  // Round 2 uses remaining 0.35 m -> cumulative cap (0.80 m) exhausted, blocks Round 3.
  b.recordBacktrackDistance(0.35);
  EXPECT_NEAR(b.cumulative_used_m, 0.80, 1e-6);
  EXPECT_NEAR(b.remainingForNextRound(), 0.0, 1e-6);
  EXPECT_FALSE(b.canBacktrack());

  // Small IDLE progress (< 0.50 m) must NOT reset cumulative debt.
  b.observeIdleProgress(5.0, 0.0, 15.0, 0.0);
  b.observeIdleProgress(5.40, 0.0, 15.0, 0.0);
  EXPECT_FALSE(b.canBacktrack());

  // Achieving >= 0.50 m net forward progress toward goal resets the budget.
  b.observeIdleProgress(5.55, 0.0, 15.0, 0.0);
  EXPECT_NEAR(b.cumulative_used_m, 0.0, 1e-6);
  EXPECT_NEAR(b.remainingForNextRound(), 0.45, 1e-6);
  EXPECT_TRUE(b.canBacktrack());
}

TEST(DeadendEscape, BacktrackBudgetCapsZeroDisplacementTimedOutAttempts) {
  go_planner_topology::BacktrackBudget b;
  // Simulate repeated zero-displacement timed-out BACKTRACK attempts (e.g. wedged in frame).
  // Each timeout must charge at least min_timeout_charge_m (0.25 m) and increment attempt count,
  // exhausting the budget in <= 3 attempts instead of looping indefinitely at 0.00 m.
  b.recordBacktrackResult(0.0, true);
  EXPECT_GE(b.cumulative_used_m, 0.25);
  EXPECT_EQ(b.consecutive_no_progress_attempts, 1);
  EXPECT_TRUE(b.canBacktrack());

  b.recordBacktrackResult(0.0, true);
  EXPECT_GE(b.cumulative_used_m, 0.50);
  EXPECT_EQ(b.consecutive_no_progress_attempts, 2);
  EXPECT_TRUE(b.canBacktrack());

  b.recordBacktrackResult(0.0, true);
  EXPECT_GE(b.cumulative_used_m, 0.75);
  EXPECT_EQ(b.consecutive_no_progress_attempts, 3);
  EXPECT_FALSE(b.canBacktrack());

  // Even with a smaller distance charge, attempt cap (<= 3) alone blocks infinite retries.
  go_planner_topology::BacktrackBudget b2;
  b2.recordBacktrackResult(0.02, false);
  b2.recordBacktrackResult(0.02, false);
  EXPECT_TRUE(b2.canBacktrack());
  b2.recordBacktrackResult(0.02, false);
  EXPECT_EQ(b2.consecutive_no_progress_attempts, 3);
  EXPECT_FALSE(b2.canBacktrack());

  // Forward progress >= 0.50 m in IDLE clears both distance debt and attempt counter.
  b2.observeIdleProgress(2.0, 0.0, 15.0, 0.0);
  b2.observeIdleProgress(2.55, 0.0, 15.0, 0.0);
  EXPECT_EQ(b2.consecutive_no_progress_attempts, 0);
  EXPECT_NEAR(b2.cumulative_used_m, 0.0, 1e-6);
  EXPECT_TRUE(b2.canBacktrack());
}

TEST(DeadendEscape, OverheadClearSagittalObbBlocksForeAftBeamsAndIgnoresNarrowCorridorWalls) {
  // 1. Heading yaw = 0 (+X): fore (+0.60 m) and aft (-0.60 m) crossbeams inside |y_local| <= 0.30 m
  //    at z in [0.45, 1.95] m MUST return false.
  const std::vector<std::array<float, 3>> fore_beam = {{{0.60f, 0.0f, 0.95f}}};
  const std::vector<std::array<float, 3>> aft_beam = {{{-0.60f, 0.15f, 1.10f}}};
  EXPECT_FALSE(go_planner_topology::isOverheadClear(0.0, 0.0, 0.0, 0.0, fore_beam));
  EXPECT_FALSE(go_planner_topology::isOverheadClear(0.0, 0.0, 0.0, 0.0, aft_beam));

  // 2. Full-height 1.08 m S-bend side walls at |y_local| = 0.54 m MUST return true (ignored!).
  const std::vector<std::array<float, 3>> sbend_side_walls = {
      {{0.0f,  0.54f, 1.10f}}, {{0.40f,  0.54f, 1.60f}}, {{-0.40f,  0.54f, 0.85f}},
      {{0.0f, -0.54f, 1.10f}}, {{0.40f, -0.54f, 1.60f}}, {{-0.40f, -0.54f, 0.85f}},
  };
  EXPECT_TRUE(go_planner_topology::isOverheadClear(0.0, 0.0, 0.0, 0.0, sbend_side_walls));

  // 3. Rotated heading yaw = +pi/2 (+Y): world (+0.54, 0) & (-0.54, 0) are side walls (clear),
  //    while world (0, +0.60) & (0, -0.60) are fore/aft beams along body X (blocked!).
  const std::vector<std::array<float, 3>> rot_side_walls = {
      {{ 0.54f, 0.20f, 1.20f}}, {{-0.54f, -0.20f, 1.20f}},
  };
  const std::vector<std::array<float, 3>> rot_fore_beam = {{{0.10f,  0.60f, 0.95f}}};
  const std::vector<std::array<float, 3>> rot_aft_beam  = {{{-0.10f, -0.60f, 0.95f}}};
  EXPECT_TRUE(go_planner_topology::isOverheadClear(0.0, 0.0, 0.0, M_PI / 2.0, rot_side_walls));
  EXPECT_FALSE(go_planner_topology::isOverheadClear(0.0, 0.0, 0.0, M_PI / 2.0, rot_fore_beam));
  EXPECT_FALSE(go_planner_topology::isOverheadClear(0.0, 0.0, 0.0, M_PI / 2.0, rot_aft_beam));
}

TEST(DeadendEscape, ContinuousCeilingHeightThreeTierClassification) {
  using go_planner_topology::CeilingRegime;
  // FAST-LIO2 anchored frame: z_base = 0.0, base_height_m = 0.439 -> floor = -0.439.
  const double z_base = 0.0;
  const double base_h = 0.439;
  const double z_floor = z_base - base_h;

  // 1. Open sky + 0.75 m workbench top + 1.08 m side walls -> +INF (OPEN).
  const std::vector<std::array<float, 3>> open_pts = {
      {{0.40f, 0.00f, static_cast<float>(z_floor + 0.75)}},  // workbench top below z_base+0.45
      {{0.20f, 0.54f, static_cast<float>(z_floor + 1.40)}},  // side wall outside |y_local|<=0.30
      {{0.20f, -0.54f, static_cast<float>(z_floor + 1.40)}},
  };
  const double z_open = go_planner_topology::overheadCeilingHeightM(0.0, 0.0, z_base, base_h, 0.0, open_pts);
  EXPECT_TRUE(std::isinf(z_open));
  EXPECT_EQ(go_planner_topology::classifyCeilingRegime(z_open), CeilingRegime::OPEN);

  // 2. High 2.10 m ceiling -> OPEN (> 1.85 m).
  const std::vector<std::array<float, 3>> high_pts = {{{0.30f, 0.0f, static_cast<float>(z_floor + 2.10)}}};
  const double z_high = go_planner_topology::overheadCeilingHeightM(0.0, 0.0, z_base, base_h, 0.0, high_pts);
  EXPECT_NEAR(z_high, 2.10, 1e-3);
  EXPECT_EQ(go_planner_topology::classifyCeilingRegime(z_high), CeilingRegime::OPEN);

  // 3. Stage 3 1.55 m suspended canopy -> MID (1.25 < z <= 1.85 m).
  const std::vector<std::array<float, 3>> mid_pts = {{{0.50f, 0.10f, static_cast<float>(z_floor + 1.55)}}};
  const double z_mid = go_planner_topology::overheadCeilingHeightM(0.0, 0.0, z_base, base_h, 0.0, mid_pts);
  EXPECT_NEAR(z_mid, 1.55, 1e-3);
  EXPECT_EQ(go_planner_topology::classifyCeilingRegime(z_mid), CeilingRegime::MID);

  // 4. Stage 2 0.95 m crossbeam -> LOW (<= 1.25 m).
  const std::vector<std::array<float, 3>> low_pts = {
      {{0.60f, 0.00f, static_cast<float>(z_floor + 1.55)}},
      {{0.50f, -0.10f, static_cast<float>(z_floor + 0.95)}},
  };
  const double z_low = go_planner_topology::overheadCeilingHeightM(0.0, 0.0, z_base, base_h, 0.0, low_pts);
  EXPECT_NEAR(z_low, 0.95, 1e-3);
  EXPECT_EQ(go_planner_topology::classifyCeilingRegime(z_low), CeilingRegime::LOW);
}

TEST(DeadendEscape, ClearanceAdaptiveArmWeightRestoresEsdfDominance) {
  // Open space (clearance >= 0.15 m): gentle regularization in [1.5, 2.5].
  for (const double clr : {0.15, 0.22, 0.35}) {
    const double w = go_planner_topology::clearanceAdaptiveArmWeight(clr, false);
    EXPECT_GE(w, 1.50);
    EXPECT_LE(w, 2.50);
  }
  // Close to obstacles (clearance < 0.15 m) or IN_PLACE_ADJUST: decays into [0.2, 0.5]
  // so arm_goal_cost stays strictly below soft_clearance_cost max (~1.41).
  for (const double clr : {-0.05, 0.03, 0.08, 0.14}) {
    const double w = go_planner_topology::clearanceAdaptiveArmWeight(clr, false);
    EXPECT_GE(w, 0.20);
    EXPECT_LE(w, 0.50);
    EXPECT_LT(w * 1.5, 1.41);  // even for large 1.5 rad^2 posture adjustment
  }
  const double w_in_place = go_planner_topology::clearanceAdaptiveArmWeight(0.30, true);
  EXPECT_GE(w_in_place, 0.20);
  EXPECT_LE(w_in_place, 0.50);
}

TEST(DeadendEscape, AheadTurnAngleDetectsUpcomingSharpBendAndClearsOnStraight) {
  // Straight path along +X for 3.0 m -> ahead_turn_angle_rad ~ 0.
  std::vector<std::array<double, 3>> straight_path;
  for (int i = 0; i <= 30; ++i) straight_path.push_back({0.1 * i, 0.0, 0.0});
  EXPECT_LT(go_planner_topology::computeAheadTurnAngleRad(straight_path, 0.0, 0.0, 0.0), 0.10);

  // 90-degree Z-bend 0.80 m ahead of robot (+X then +Y).
  std::vector<std::array<double, 3>> zbend_path;
  for (int i = 0; i <= 8; ++i) zbend_path.push_back({0.1 * i, 0.0, 0.0});
  for (int i = 1; i <= 15; ++i) zbend_path.push_back({0.8, 0.1 * i, 0.0});
  const double turn_ahead = go_planner_topology::computeAheadTurnAngleRad(zbend_path, 0.0, 0.0, 0.0);
  EXPECT_GT(turn_ahead, 0.70);
  EXPECT_NEAR(turn_ahead, M_PI / 2.0, 0.20);

  // After exiting bend onto straight +Y leg (robot yaw = +pi/2), ahead turn drops below 0.45 rad.
  const double turn_after = go_planner_topology::computeAheadTurnAngleRad(zbend_path, 0.8, 0.6, M_PI / 2.0);
  EXPECT_LT(turn_after, 0.20);
}

TEST(DeadendEscape, AsymmetricForwardObbEarlyBeamDetectionAndCeilingOverrideArmWeight) {
  const double z_base = 0.0, base_h = 0.439, z_floor = z_base - base_h;
  // 1. Low 0.95 m beam 1.45 m AHEAD (x_local = +1.45 <= 1.55) MUST be detected early.
  const std::vector<std::array<float, 3>> ahead_beam = {
      {{1.45f, 0.05f, static_cast<float>(z_floor + 0.95)}}};
  const double z_ahead = go_planner_topology::overheadCeilingHeightM(
      0.0, 0.0, z_base, base_h, 0.0, ahead_beam, -0.85, 1.55, 0.30);
  EXPECT_NEAR(z_ahead, 0.95, 1e-3);
  EXPECT_EQ(go_planner_topology::classifyCeilingRegime(z_ahead),
            go_planner_topology::CeilingRegime::LOW);

  // 2. Low 0.95 m beam 1.10 m BEHIND (x_local = -1.10 < -0.85) MUST be ignored.
  const std::vector<std::array<float, 3>> behind_beam = {
      {{-1.10f, 0.00f, static_cast<float>(z_floor + 0.95)}}};
  EXPECT_TRUE(std::isinf(go_planner_topology::overheadCeilingHeightM(
      0.0, 0.0, z_base, base_h, 0.0, behind_beam, -0.85, 1.55, 0.30)));

  // 3. Ceiling height exceeded overrides low-clearance & IN_PLACE_ADJUST decay to [3.0, 4.0].
  const double w_override = go_planner_topology::clearanceAdaptiveArmWeight(0.04, true, true);
  EXPECT_GE(w_override, 3.0);
  EXPECT_LE(w_override, 4.0);
  // Once rod safely drops within ceiling envelope, weight immediately decays back to [0.2, 0.5].
  const double w_safe = go_planner_topology::clearanceAdaptiveArmWeight(0.04, true, false);
  EXPECT_GE(w_safe, 0.20);
  EXPECT_LE(w_safe, 0.50);
}

TEST(DeadendEscape, BacktrackBudgetAutoResetsAfterLocalDisplacementInIdle) {
  go_planner_topology::BacktrackBudget b;
  // Exhaust all 3 attempts at local stall (5.0, 1.0).
  b.markBacktrackAnchor(5.0, 1.0);
  b.recordBacktrackResult(0.05, true, 5.0, 1.0);
  b.recordBacktrackResult(0.05, true, 5.0, 1.0);
  b.recordBacktrackResult(0.05, true, 5.0, 1.0);
  EXPECT_FALSE(b.canBacktrack());

  // Move only 1.0 m away laterally (goal distance unchanged!) -> still exhausted.
  b.observeIdleProgress(5.0, 2.0, 20.0, 1.5);
  EXPECT_FALSE(b.canBacktrack());

  // Move >= 1.50 m away from previous stall anchor (5.0, 1.0) in IDLE -> auto-reset!
  b.observeIdleProgress(5.0, 2.6, 20.0, 1.5);
  EXPECT_TRUE(b.canBacktrack());
  EXPECT_EQ(b.consecutive_no_progress_attempts, 0);
  EXPECT_NEAR(b.cumulative_used_m, 0.0, 1e-6);
}

TEST(DeadendEscape, ConvergedLowPostureDoesNotFalseThrottleUnderLowBeamAndTransitionFloorIsAtLeast6CmPerSec) {
  // 1. Already flattened low rod (rod_z_surface = 0.87 m due to +0.045 m radius + pitch,
  //    low_arm_max_err = 0.12 rad < 0.25, clearance = 0.065 >= 0.03 m) before a 0.94 m beam
  //    MUST NOT trigger ceiling_height_exceeded throttle.
  EXPECT_FALSE(go_planner_topology::shouldThrottleForCeilingHeight(0.94, 0.87, 0.12, 0.065));
  // If clearance itself drops below 3 cm, still throttle/pull down safely.
  EXPECT_TRUE(go_planner_topology::shouldThrottleForCeilingHeight(0.94, 0.87, 0.12, 0.02));
  // Upright or mid-transition rod (low_arm_max_err = 0.85 >= 0.25, rod_z = 1.45 m) MUST throttle.
  EXPECT_TRUE(go_planner_topology::shouldThrottleForCeilingHeight(0.95, 1.45, 0.85, 0.20));
  // Open sky (+INF) never throttles.
  EXPECT_FALSE(go_planner_topology::shouldThrottleForCeilingHeight(
      std::numeric_limits<double>::infinity(), 1.65, 1.50, 0.25));

  // 2. Mandatory high->low transition floor keeps cruise >= 0.06 m/s (avoiding 0.015 m/s crawl).
  const double scale_14 = go_planner_topology::ceilingTransitionBaseScale(1.0, 0.14, 0.06);
  EXPECT_GE(scale_14 * 0.14, 0.06 - 1e-6);
  EXPECT_LT(scale_14, 0.50);
  const double scale_50 = go_planner_topology::ceilingTransitionBaseScale(1.0, 0.50, 0.06);
  EXPECT_GE(scale_50 * 0.50, 0.06 - 1e-6);
}

TEST(DeadendEscape, InPlaceAdjustAllowsBoundedReverseForThreePointTurnAndNewGoalResetsBudget) {
  // 1. Normal solvable narrow-bend passage (clearance >= 0.03 m) MUST strictly return 0.0f
  //    even if shield/stall flags are passed; transient < 3 cm without failures/shield/stall also 0.0f.
  EXPECT_NEAR(go_planner_topology::inPlaceAdjustMaxReverseVx(true, 0, 0.045), 0.0f, 1e-6f);
  EXPECT_NEAR(go_planner_topology::inPlaceAdjustMaxReverseVx(true, 2, 0.015), 0.0f, 1e-6f);
  EXPECT_NEAR(go_planner_topology::inPlaceAdjustMaxReverseVx(true, 3, 0.045), 0.0f, 1e-6f);
  EXPECT_NEAR(go_planner_topology::inPlaceAdjustMaxReverseVx(true, 0, 0.045, true, 2.0), 0.0f, 1e-6f);
  // Genuine < 3 cm wall lock unlocks 0.10 m/s reverse via:
  //   (a) consecutive MPPI failures >= 3, OR
  //   (b) 50 Hz shield hard-stop below 3 cm (even when MPPI nominal_valid=1 -> failures=0!), OR
  //   (c) IN_PLACE_ADJUST stalled >= 1.0 s below 3 cm.
  EXPECT_NEAR(go_planner_topology::inPlaceAdjustMaxReverseVx(true, 3, 0.015), 0.10f, 1e-6f);
  EXPECT_NEAR(go_planner_topology::inPlaceAdjustMaxReverseVx(true, 5, 0.0), 0.10f, 1e-6f);
  EXPECT_NEAR(go_planner_topology::inPlaceAdjustMaxReverseVx(true, 0, 0.022, true, 0.0), 0.10f, 1e-6f);
  EXPECT_NEAR(go_planner_topology::inPlaceAdjustMaxReverseVx(true, 0, 0.022, false, 1.0), 0.10f, 1e-6f);
  EXPECT_NEAR(go_planner_topology::inPlaceAdjustMaxReverseVx(true, 0, 0.022, false, 0.5), 0.0f, 1e-6f);
  // Task15 (use_low_long_mode = false) remains untouched at 0.0 m/s.
  EXPECT_NEAR(go_planner_topology::inPlaceAdjustMaxReverseVx(false, 5, 0.01, true, 2.0), 0.0f, 1e-6f);

  // Coordinated IN_PLACE_ADJUST directive:
  //   - Pinned < 3 cm (shield hard stop) -> max_vx == 0.0, prefer_reverse == true,
  //     enable_reverse_prior == true, solver_goal pulled 0.30 m behind start along -heading.
  const double start_x = 2.62, start_y = 1.02, start_yaw = 1.324;
  const double fwd_x = 3.20, fwd_y = 1.60, fwd_yaw = 0.25;
  const auto pull = go_planner_topology::buildInPlaceAdjustDirective(
      true, 0, 0.015, true, 0.0, 0.14f, start_x, start_y, start_yaw, fwd_x, fwd_y, fwd_yaw, 0.30);
  EXPECT_TRUE(pull.reverse_pullback_active);
  EXPECT_NEAR(pull.max_vx, 0.0f, 1e-6f);
  EXPECT_NEAR(pull.max_reverse_vx, 0.22f, 1e-6f);
  EXPECT_NEAR(pull.goal_yaw_weight, 0.5f, 1e-6f);
  EXPECT_TRUE(pull.prefer_reverse);
  EXPECT_TRUE(pull.enable_reverse_prior);
  EXPECT_NEAR(pull.goal_x, start_x - 0.30 * std::cos(start_yaw), 1e-6);
  EXPECT_NEAR(pull.goal_y, start_y - 0.30 * std::sin(start_yaw), 1e-6);
  EXPECT_NEAR(pull.goal_yaw, start_yaw, 1e-6);
  //   - Normal >= 3 cm clearance -> forward max_vx = 0.65 * 0.14, prefer_reverse == false,
  //     original forward solver_goal & goal_yaw_weight = 5.0 preserved intact.
  const auto norm = go_planner_topology::buildInPlaceAdjustDirective(
      true, 0, 0.045, false, 0.0, 0.14f, start_x, start_y, start_yaw, fwd_x, fwd_y, fwd_yaw, 0.30);
  EXPECT_FALSE(norm.reverse_pullback_active);
  EXPECT_NEAR(norm.max_vx, 0.14f * 0.65f, 1e-6f);
  EXPECT_NEAR(norm.max_reverse_vx, 0.0f, 1e-6f);
  EXPECT_NEAR(norm.goal_yaw_weight, 5.0f, 1e-6f);
  EXPECT_FALSE(norm.prefer_reverse);
  EXPECT_FALSE(norm.enable_reverse_prior);
  EXPECT_NEAR(norm.goal_x, fwd_x, 1e-6);
  EXPECT_NEAR(norm.goal_y, fwd_y, 1e-6);
  EXPECT_NEAR(norm.goal_yaw, fwd_yaw, 1e-6);

  // Shield state parser + hard-stop detector + 0.50 s FORCE_REPLAN warm-start cooldown.
  std::string parsed_reason;
  double parsed_clr = 0.0;
  EXPECT_TRUE(go_planner_topology::parseShieldStateSummary(
      "reason=raw_cloud_actual_command_below_clearance_force_replan raw_preview_clearance=0.0215 speed=0",
      parsed_reason, parsed_clr));
  EXPECT_EQ(parsed_reason, "raw_cloud_actual_command_below_clearance_force_replan");
  EXPECT_NEAR(parsed_clr, 0.0215, 1e-6);
  EXPECT_TRUE(go_planner_topology::isShieldHardStopBelowClearance(parsed_reason, parsed_clr));
  EXPECT_TRUE(go_planner_topology::parseShieldStateSummary(
      "reason=tracking_discrete_candidate raw_preview_clearance=0.145 speed=0.12",
      parsed_reason, parsed_clr));
  EXPECT_FALSE(go_planner_topology::isShieldHardStopBelowClearance(parsed_reason, parsed_clr));
  EXPECT_TRUE(go_planner_topology::shouldResetWarmStartForForceReplan(10.0, 0.0, false, 0.50));
  EXPECT_FALSE(go_planner_topology::shouldResetWarmStartForForceReplan(10.20, 10.0, true, 0.50));
  EXPECT_TRUE(go_planner_topology::shouldResetWarmStartForForceReplan(10.50, 10.0, true, 0.50));

  // 2. New goal generation always resets exhausted BacktrackBudget.
  go_planner_topology::BacktrackBudget b;
  b.onNewGoal(1);
  b.recordBacktrackResult(0.30, true, 12.9, 2.6);
  b.recordBacktrackResult(0.30, true, 12.9, 2.6);
  b.recordBacktrackResult(0.30, true, 12.9, 2.6);
  EXPECT_FALSE(b.canBacktrack());
  // Calling with same goal generation does not clear debt prematurely.
  b.onNewGoal(1);
  EXPECT_FALSE(b.canBacktrack());
  // New goal generation 2 immediately resets attempts & cumulative distance.
  b.onNewGoal(2);
  EXPECT_TRUE(b.canBacktrack());
  EXPECT_EQ(b.consecutive_no_progress_attempts, 0);
  EXPECT_NEAR(b.cumulative_used_m, 0.0, 1e-6);
}

TEST(DeadendEscape, IdleMidLowArmBaseScaleAndTightenedObbLowCeilingDebounce) {
  // 1. Whenever clearance >= 0.03 m, both MID (0.65x) and LOW (0.35x -> ~0.049 m/s) stay
  //    cleanly >= 0.35x above the 0.015 m/s hard actuator deadzone; only < 0.03 m drops to 0.05x.
  EXPECT_NEAR(go_planner_topology::idleMidLowArmBaseScale(true, 0.040, 0.90), 0.65, 1e-9);
  EXPECT_NEAR(go_planner_topology::idleMidLowArmBaseScale(true, 0.025, 0.90), 0.05, 1e-9);
  EXPECT_NEAR(go_planner_topology::idleMidLowArmBaseScale(true, 0.100, 0.90), 1.0, 1e-9);
  EXPECT_NEAR(go_planner_topology::idleMidLowArmBaseScale(true, 0.060, 0.30), 1.0, 1e-9);
  EXPECT_NEAR(go_planner_topology::idleMidLowArmBaseScale(false, 0.065, 0.90), 0.35, 1e-9);
  EXPECT_NEAR(go_planner_topology::idleMidLowArmBaseScale(false, 0.035, 0.90), 0.35, 1e-9);
  EXPECT_NEAR(go_planner_topology::idleMidLowArmBaseScale(false, 0.025, 0.90), 0.05, 1e-9);
  EXPECT_NEAR(go_planner_topology::idleMidLowArmBaseScale(false, 0.095, 0.90), 1.0, 1e-9);
  EXPECT_NEAR(go_planner_topology::idleMidLowArmBaseScale(false, 0.045, 0.30), 1.0, 1e-9);

  // 2. Tightened half_y = 0.32 m rejects side workbench/wall clutter at |y_local| = 0.48 m,
  //    and min_cluster_points = 3 ignores isolated 1-2 stray points at 0.90 m while detecting
  //    genuine >= 3-point overhead beams/canopies.
  const double z_base = 0.0, base_h = 0.439, z_floor = z_base - base_h;
  const std::vector<std::array<float, 3>> s3_with_stray = {
      // Side workbench clutter outside |y_local| <= 0.32 m -> ignored
      {{0.50f,  0.48f, static_cast<float>(z_floor + 0.90)}},
      {{0.55f,  0.50f, static_cast<float>(z_floor + 0.90)}},
      {{0.60f, -0.45f, static_cast<float>(z_floor + 0.92)}},
      // Two isolated stray points inside |y| <= 0.32 at 0.90 m (< 3 points) -> rejected by 3rd-lowest
      {{0.50f,  0.10f, static_cast<float>(z_floor + 0.90)}},
      {{0.52f, -0.10f, static_cast<float>(z_floor + 0.91)}},
      // Genuine 1.55 m overhead canopy (>= 3 points inside |y| <= 0.32) -> detected as 1.55 m!
      {{0.40f,  0.00f, static_cast<float>(z_floor + 1.55)}},
      {{0.50f,  0.12f, static_cast<float>(z_floor + 1.55)}},
      {{0.60f, -0.12f, static_cast<float>(z_floor + 1.55)}},
  };
  const double z_s3 = go_planner_topology::overheadCeilingHeightM(
      0.0, 0.0, z_base, base_h, 0.0, s3_with_stray, -0.85, 1.55, 0.32, 3);
  EXPECT_NEAR(z_s3, 1.55, 1e-3);
  EXPECT_EQ(go_planner_topology::classifyCeilingRegime(z_s3),
            go_planner_topology::CeilingRegime::MID);

  // 3. LowCeilingDebounce suppresses single-frame 0.90 m dip and confirms on >= 2 consecutive frames.
  go_planner_topology::LowCeilingDebounce db;
  EXPECT_NEAR(db.filter(1.55), 1.55, 1e-6);
  EXPECT_NEAR(db.filter(0.90), 1.55, 1e-6);  // 1st frame -> held at 1.55 m (MID)
  EXPECT_NEAR(db.filter(1.54), 1.54, 1e-6);  // recovered -> streak reset
  EXPECT_NEAR(db.filter(0.95), 1.54, 1e-6);  // 1st frame of real beam
  EXPECT_NEAR(db.filter(0.95), 0.95, 1e-6);  // 2nd consecutive frame -> confirmed LOW!
}

TEST(DeadendEscape, InPlacePullbackLatchHysteresisPreventsThreeCmWallChatter) {
  // Normal >= 3 cm clearance never latches ON.
  EXPECT_FALSE(go_planner_topology::updateInPlacePullbackLatch(
      false, true, 0, 0.032, false, 0.0, 0.0, 0.0));
  // Pinned < 3 cm with shield hard-stop latches ON.
  EXPECT_TRUE(go_planner_topology::updateInPlacePullbackLatch(
      false, true, 0, 0.026, true, 0.0, 0.0, 0.0));
  // Once latched, stays ON across 0.032 m / 0.040 m chatter until >= 0.045 m or backed out 0.12 m.
  EXPECT_TRUE(go_planner_topology::updateInPlacePullbackLatch(
      true, true, 0, 0.032, false, 0.0, 0.02, 0.4));
  EXPECT_TRUE(go_planner_topology::updateInPlacePullbackLatch(
      true, true, 0, 0.040, false, 0.0, 0.08, 0.9));
  // Releases cleanly once clearance >= 0.045 m.
  EXPECT_FALSE(go_planner_topology::updateInPlacePullbackLatch(
      true, true, 0, 0.046, false, 0.0, 0.06, 0.8));
  // Releases cleanly once backed out >= 0.12 m.
  EXPECT_FALSE(go_planner_topology::updateInPlacePullbackLatch(
      true, true, 0, 0.038, false, 0.0, 0.13, 1.0));
  // Releases cleanly on 1.5 s timeout so narrow corridors never stall in reverse.
  EXPECT_FALSE(go_planner_topology::updateInPlacePullbackLatch(
      true, true, 0, 0.025, true, 1.5, 0.02, 1.5));
  // Latched directive enforces max_vx == 0, >= 0.22 m/s reverse cap, and reverse subgoal.
  const auto d = go_planner_topology::buildInPlaceAdjustDirective(
      true, 0, 0.035, false, 0.0, 0.14f, 3.45, 0.53, 1.0, 4.0, 1.3, 1.5, 0.30, true);
  EXPECT_TRUE(d.reverse_pullback_active);
  EXPECT_FLOAT_EQ(d.max_vx, 0.0f);
  EXPECT_GE(d.max_reverse_vx, 0.22f);
  EXPECT_TRUE(d.prefer_reverse);
  EXPECT_TRUE(d.enable_reverse_prior);
  EXPECT_NEAR(d.goal_x, 3.45 - 0.30 * std::cos(1.0), 1e-6);
  EXPECT_NEAR(d.goal_y, 0.53 - 0.30 * std::sin(1.0), 1e-6);
  // Task15 (use_low_long_mode = false) never latches.
  EXPECT_FALSE(go_planner_topology::updateInPlacePullbackLatch(
      false, false, 5, 0.015, true, 2.0, 0.0, 0.0));
}

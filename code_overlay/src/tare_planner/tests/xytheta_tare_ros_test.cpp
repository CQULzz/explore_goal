#include "sensor_coverage_planner/sensor_coverage_planner_ground.h"
#include "ht_cost/xytheta_integration.h"
#include <gtest/gtest.h>
#include <grid_map_core/iterators/GridMapIterator.hpp>
#include <grid_map_ros/GridMapRosConverter.hpp>
#include <thread>

namespace sensor_coverage_planner_3d_ns {
using exploration_path_ns::ExplorationPath;

// Exercise the real planner up to the publication boundary. Do not initialize
// the mission, start timers, or publish permission, waypoints, paths or speed.
struct InputCallbackTestAccess {
  static void run(bool enabled) {
    if (!rclcpp::ok()) rclcpp::init(0, nullptr);
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "--params-file", HT_SOURCE_ROOT "/config/indoor.yaml"});
    std::vector<rclcpp::Parameter> overrides{
        {"ht_enabled", true}, {"ht_score_semantics", "configuration"},
        {"ht_directions_calibrated", true}, {"ht_map_timeout", 60.},
        {"ht_topic", "/t6_fixture"}, {"ht_validity_radius", 0.2}};
    if (enabled) overrides.emplace_back("ht_xytheta_exploration_enabled", true);
    options.parameter_overrides(overrides);
    auto node = std::make_shared<SensorCoveragePlanner3D>(options);
    auto& n = *node;
    n.ReadParameters();
    n.viewpoint_manager_ = std::make_shared<viewpoint_manager_ns::ViewPointManager>(node);
    auto& views = *n.viewpoint_manager_;
    auto ht = views.HT();
    ASSERT_TRUE(ht->tareCoverage());
    ASSERT_EQ(ht->xythetaExploration(), enabled);
    ASSERT_FALSE(ht->xythetaExploration(true));
    if (!enabled) {
      ExplorationPath short_path;
      short_path.Append(exploration_path_ns::Node(Eigen::Vector3d::Zero()));
      short_path.Append(exploration_path_ns::Node(Eigen::Vector3d(1.6, 0, 0)));
      EXPECT_TRUE(n.ConcatenateGlobalLocalPath({}, short_path).nodes_.empty());
      EXPECT_FALSE(ht->explorationSnapshot());
      return;
    }

    n.robot_position_.z = 0.75;
    n.robot_yaw_ = 0;
    n.force_hold_ = false;
    n.local_coverage_planner_ =
        std::make_shared<local_coverage_planner_ns::LocalCoveragePlanner>(node);
    auto& local = *n.local_coverage_planner_;
    local.SetViewPointManager(n.viewpoint_manager_);
    const Eigen::Vector3d robot(0, 0, 0.75);
    local.SetRobotPosition(robot);
    local.SetRobotYaw(0);
    views.UpdateRobotPosition(robot);
    views.CheckViewPointCollision(std::make_shared<pcl::PointCloud<pcl::PointXYZI>>());
    auto set_view = [&](double x) {
      const int id = views.GetViewPointInd(Eigen::Vector3d(x, 0, 0.75));
      geometry_msgs::msg::Point p;
      p.x = x; p.z = 0.75;
      views.SetViewPointPosition(id, p);
      views.SetViewPointCollision(id, false);
      views.SetViewPointConnected(id, true);
      views.SetViewPointInLineOfSight(id, true);
      views.SetViewPointVisited(id, false);
      views.SetViewPointInExploringCell(id, true);
      return id;
    };
    const int b = set_view(1.6), q = set_view(3.9);
    ASSERT_NE(b, q);

    grid_map::GridMap grid;
    grid.setFrameId("map");
    grid.setGeometry(grid_map::Length(12, 6), .1);
    for (int k = 0; k < 8; ++k) grid.add("ht_dir_" + std::to_string(k), .92f);
    grid.add("ht_valid", 1.f);
    grid.add("ht_observation_valid", 1.f);
    grid.add("ht_obstacle", 0.f);
    grid.add("ht_elevation", .1f);
    grid.add("ht_uncertain_evidence", 0.f);
    for (grid_map::GridMapIterator it(grid); !it.isPastEnd(); ++it) {
      grid_map::Position p;
      grid.getPosition(*it, p);
      if (std::abs(p.y()) > .7) grid.at("ht_obstacle", *it) = 1.f;
      else if (p.x() > 2.4 && p.x() < 2.8) {
        grid.at("ht_observation_valid", *it) = grid.at("ht_valid", *it) = 0.f;
        grid.at("ht_elevation", *it) = 99.f;  // must never enter visibility data
      }
    }
    auto publisher = n.create_publisher<grid_map_msgs::msg::GridMap>("/t6_fixture", 1);
    auto send = [&](uint64_t source = 0) {
      grid.setTimestamp(source ? source : n.now().nanoseconds());
      publisher->publish(*grid_map::GridMapRosConverter::toMessage(grid));
      for (int i = 0; i < 40; ++i) {
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    };
    send();
    ht->beginCycle();
    ASSERT_TRUE(ht->explorationSnapshot());
    EXPECT_FALSE(ht->explorationSnapshot()->measured({}));  // legacy support has no provenance
    grid.add("ht_measured_valid", 1.f);
    grid.add("ht_interpolated", 0.f);
    for (const auto& layer : {"ht_measured_valid", "ht_interpolated", "ht_uncertain_evidence"}) {
      auto& at_edge = grid.atPosition(layer, grid_map::Position(.16, 0.));
      const float saved = at_edge;
      at_edge = 1.f - saved;
      send();
      ht->beginCycle();
      ASSERT_TRUE(ht->explorationSnapshot());
      EXPECT_FALSE(ht->explorationSnapshot()->measured({})) << layer;
      at_edge = saved;
    }
    send();
    ht->beginCycle();
    auto frozen = ht->explorationSnapshot();
    ASSERT_TRUE(frozen);
    EXPECT_TRUE(frozen->measured({}));
    size_t missing;
    int channel;
    ASSERT_TRUE(frozen->map->cellAndChannel(2.6, 0., 0., missing, channel));
    EXPECT_FALSE(frozen->visibility.observed_ground[missing]);
    EXPECT_TRUE(std::isnan(frozen->visibility.known_elevation_m[missing]));
    ASSERT_GT(views.GetViewPointCandidate(), 0);
    ASSERT_TRUE(views.IsViewPointCandidate(b));
    ASSERT_TRUE(views.IsViewPointCandidate(q));
    for (int i = 0; i < 100; ++i) views.AddUncoveredPoint(b, i);
    for (int i = 0; i < 50; ++i) views.AddUncoveredFrontierPoint(q, i);

    using exploration_path_ns::NodeType;
    ExplorationPath global;
    auto append = [&](double x, NodeType type) {
      exploration_path_ns::Node node(Eigen::Vector3d(x, 0, .75));
      node.type_ = type;
      global.Append(node);
    };
    auto route = [&](int ground, int frontier) {
      ExplorationPath path;
      n.LocalPlanning(ground, frontier, global, path);
      n.exploration_path_ = n.ConcatenateGlobalLocalPath(global, path);
      n.lookahead_point_update_ =
          n.GetLookAheadPoint(n.exploration_path_, {}, n.lookahead_point_);
      n.lookahead_point_update_ = n.RouteTareWaypoint(n.exploration_path_);
    };
    route(100, 50);
    ASSERT_TRUE(n.lookahead_point_update_) << local.XYThetaReason();
    EXPECT_EQ(local.XYThetaReason(), "SELECTED_SUPPLEMENT_OBSERVATION");
    EXPECT_LT(n.exploration_path_.GetLength(), 5.);
    EXPECT_DOUBLE_EQ(n.lookahead_point_.x(), 1.6);
    EXPECT_TRUE(local.GetHTPath().poses.empty());
    geometry_msgs::msg::PointStamped waypoint;
    ASSERT_TRUE(n.PrepareWaypoint(waypoint)) << local.XYThetaReason();
    EXPECT_DOUBLE_EQ(waypoint.point.x, 1.6);
    ASSERT_GT(local.GetHTPath().poses.size(), 1u);
    EXPECT_DOUBLE_EQ(local.GetHTPath().poses.back().pose.position.x, 1.6);
    const auto stamp = local.GetHTPath().header.stamp;
    ASSERT_TRUE(n.RouteTareWaypoint(n.exploration_path_));
    ASSERT_TRUE(n.PrepareWaypoint(waypoint));
    EXPECT_EQ(stamp, local.GetHTPath().header.stamp);

    grid.atPosition("ht_obstacle", grid_map::Position(.9, 0.)) = 1.f;
    send();
    EXPECT_EQ(ht->explorationSnapshot(), frozen);
    EXPECT_FALSE(ht->explorationSnapshotCurrent());
    EXPECT_FALSE(n.PrepareWaypoint(waypoint));
    EXPECT_EQ(local.XYThetaReason(), "PREFIX_HT_BLOCKED");
    EXPECT_TRUE(local.GetHTPath().poses.empty());
    EXPECT_EQ(waypoint.point, n.robot_position_);
    EXPECT_FALSE(n.lookahead_point_update_);
    auto veto = ht->explorationSnapshot();
    ASSERT_TRUE(veto);
    grid.atPosition("ht_obstacle", grid_map::Position(.9, 0.)) = 0.f;
    send(grid.getTimestamp() - 100000000u);
    ht->beginCycle();
    EXPECT_EQ(ht->explorationSnapshot(), veto);
    EXPECT_FALSE(n.PrepareWaypoint(waypoint));
    send();
    ht->beginCycle();
    ASSERT_TRUE(ht->explorationSnapshot());
    EXPECT_GT(ht->explorationSnapshot()->version, veto->version);
    append(0., NodeType::ROBOT);
    append(1.6, NodeType::GLOBAL_VIA_POINT);
    append(12., NodeType::GLOBAL_VIEWPOINT);
    route(100, 50);
    EXPECT_TRUE(n.PrepareWaypoint(waypoint));
    EXPECT_EQ(local.XYThetaReason(), "SELECTED_SUPPLEMENT_OBSERVATION");
    EXPECT_DOUBLE_EQ(waypoint.point.x, 1.6);
    global.Reset();
    views.SetViewPointVisited(b, true);
    views.SetViewPointVisited(q, true);
    route(100, 50);
    EXPECT_FALSE(n.PrepareWaypoint(waypoint));
    EXPECT_FALSE(local.IsLocalCoverageComplete());
    EXPECT_TRUE(local.GetHTPath().poses.empty());
    // No local gain. Another room still needs a visit beyond the HT window.
    grid.get("ht_valid").setOnes();
    grid.get("ht_observation_valid").setOnes();
    grid.get("ht_elevation").setConstant(.1f);
    send();
    ht->beginCycle();
    append(0., NodeType::ROBOT);
    append(1.6, NodeType::GLOBAL_VIA_POINT);
    append(12., NodeType::GLOBAL_VIEWPOINT);
    route(0, 0);
    EXPECT_EQ(local.XYThetaReason(), "SELECTED_TARE_NAVIGATION");
    EXPECT_FALSE(local.IsLocalCoverageComplete());
    ASSERT_TRUE(n.PrepareWaypoint(waypoint)) << local.XYThetaReason();
    EXPECT_GT(waypoint.point.x, 0.);
    EXPECT_LT(waypoint.point.x, 6.);
    ASSERT_GT(local.GetHTPath().poses.size(), 1u);
    grid.atPosition("ht_obstacle", grid_map::Position(.9, 0.)) = 1.f;
    send();
    EXPECT_FALSE(n.PrepareWaypoint(waypoint));
    EXPECT_TRUE(local.GetHTPath().poses.empty());
    global.Reset();
    append(0., NodeType::ROBOT);
    append(-1., NodeType::GLOBAL_VIA_POINT);
    append(-12., NodeType::HOME);
    route(0, 0);
    EXPECT_TRUE(local.IsLocalCoverageComplete());
    EXPECT_FALSE(n.PrepareWaypoint(waypoint));
    n.local_coverage_planner_.reset();
  }
};

TEST(XYThetaTare, DefaultOffKeepsNativeShortPathRule) { InputCallbackTestAccess::run(false); }
TEST(XYThetaTare, NearSupplementSurvivesUntilLatestMapVeto) { InputCallbackTestAccess::run(true); }
}  // namespace sensor_coverage_planner_3d_ns

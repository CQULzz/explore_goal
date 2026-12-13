/**
 * @file local_coverage_planner.cpp
 * @author Chao Cao (ccao1@andrew.cmu.edu)
 * @brief Class that ensures coverage in the surroundings of the robot
 * @version 0.1
 * @date 2021-05-31
 *
 * @copyright Copyright (c) 2021
 *
 */

#include "local_coverage_planner/local_coverage_planner.h"
#include "ht_cost/xytheta_integration.h"

namespace local_coverage_planner_ns {
const std::string LocalCoveragePlanner::kRuntimeUnit = "us";

bool LocalCoveragePlannerParameter::ReadParameters(rclcpp::Node::SharedPtr nh) {
  nh->get_parameter("kMinAddPointNumSmall", kMinAddPointNum);
  nh->get_parameter("kMinAddFrontierPointNum", kMinAddFrontierPointNum);
  nh->get_parameter("kGreedyViewPointSampleRange", kGreedyViewPointSampleRange);
  nh->get_parameter("kLocalPathOptimizationItrMax",
                    kLocalPathOptimizationItrMax);

  return true;
}
LocalCoveragePlanner::LocalCoveragePlanner(rclcpp::Node::SharedPtr nh)
    : node_(nh),lookahead_point_update_(false), use_frontier_(true),
      local_coverage_complete_(false) {
  parameters_.ReadParameters(nh);
  tare_order_pub_=nh->create_publisher<std_msgs::msg::String>("/tare_tsp_order",10);
  ht_path_pub_=nh->create_publisher<nav_msgs::msg::Path>("/ht_xytheta_path",rclcpp::QoS(1).reliable());
  ht_rejection_sub_=nh->create_subscription<nav_msgs::msg::Path>("/ht_execution_rejected_edge",5,
    [this](nav_msgs::msg::Path::ConstSharedPtr msg) {
      if (msg->header.frame_id!="map" || msg->poses.size()!=2 ||
          msg->header.stamp!=ht_output_path_.header.stamp || ht_output_path_.poses.empty()) return;
      auto decode=[](const geometry_msgs::msg::Pose& p) {
        const auto& q=p.orientation;
        return ht_cost_ns::Pose2{p.position.x,p.position.y,
          std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))};
      };
      const auto a=decode(msg->poses[0].pose),b=decode(msg->poses[1].pose);
      for (double v:{a.x,a.y,a.yaw,b.x,b.y,b.yaw}) if (!std::isfinite(v)) return;
      const double now=node_->now().seconds();
      ht_execution_failures_.add(a,b,now);ht_commitment_.reject(now);
      if (xytheta_exploration_ && xytheta_exploration_->decision().has_target) {
        xytheta_exploration_->hold("XYTHETA_FOLLOWER_REJECTED");
        viewpoint_manager_->HT()->publishPermission(false);
      }
      ht_previous_target_=-1;ht_output_target_=-1;
      ht_output_path_.poses.clear();ht_candidate_path_.poses.clear();
      // Same mutually exclusive callback group as planning: invalidation and
      // the next search cannot race. Revoke the old path immediately.
      PublishHTPath();
      RCLCPP_WARN(node_->get_logger(),"Execution rejected HT edge (%.2f,%.2f)->(%.2f,%.2f); replan with 6s edge cooldown",
                  a.x,a.y,b.x,b.y);
    });
  xytheta_config_.cell=nh->declare_parameter<double>("xytheta_cell",0.3);
  xytheta_config_.headings=nh->declare_parameter<int>("xytheta_headings",32);
  const auto turn_degrees=nh->declare_parameter<std::vector<double>>(
    "xytheta_turn_angles_deg",{11.25,22.5});
  if (turn_degrees.empty()) throw std::invalid_argument("Empty XYtheta motion-angle set");
  for (double angle:turn_degrees) {
    if (!std::isfinite(angle) || angle<=0 || angle>90)
      throw std::invalid_argument("Invalid XYtheta motion angle");
    xytheta_config_.turn_angles.push_back(angle*ht_cost_ns::kPi/180.0);
  }
  ht_tracking_margin_=nh->declare_parameter<double>("xytheta_tracking_margin",0.12);
  if (!std::isfinite(ht_tracking_margin_) || ht_tracking_margin_<0 || ht_tracking_margin_>1)
    throw std::invalid_argument("Invalid XYtheta tracking margin");
  ht_heading_margin_=nh->declare_parameter<double>("xytheta_heading_margin",0.0);
  if (!std::isfinite(ht_heading_margin_) || ht_heading_margin_<0 || ht_heading_margin_>=ht_cost_ns::kPi/8 ||
      xytheta_config_.headings<8 || xytheta_config_.headings>64 || xytheta_config_.headings%8)
    throw std::invalid_argument("Invalid XYtheta heading resolution/reserve");
  xytheta_config_.drive_step=nh->declare_parameter<double>("xytheta_drive_step",0.4);
  xytheta_config_.goal_radius=nh->declare_parameter<double>("xytheta_goal_radius",0.35);
  xytheta_config_.max_radius=nh->declare_parameter<double>("xytheta_max_radius",7.0);
  xytheta_config_.max_search_seconds=nh->declare_parameter<double>("xytheta_search_seconds",0.15);
  xytheta_config_.max_expansions=nh->declare_parameter<int>("xytheta_max_expansions",8000);
  ht_commitment_.stall_seconds=nh->declare_parameter<double>("xytheta_stall_seconds",12.0);
  ht_commitment_.cooldown_seconds=nh->declare_parameter<double>("xytheta_goal_cooldown_seconds",20.0);
  ht_guide_progress_.stall_seconds=nh->declare_parameter<double>("xytheta_guide_stall_seconds",60.0);
  ht_guide_progress_.cooldown_seconds=nh->declare_parameter<double>("xytheta_guide_cooldown_seconds",180.0);
  ht_guide_progress_.stationary_stall_seconds=nh->declare_parameter<double>("xytheta_guide_stationary_seconds",12.0);
  ht_cycle_search_seconds_=nh->declare_parameter<double>("xytheta_cycle_search_seconds",0.35);
  if (!std::isfinite(ht_cycle_search_seconds_) || ht_cycle_search_seconds_<=0 ||
      !std::isfinite(ht_guide_progress_.stationary_stall_seconds) || ht_guide_progress_.stationary_stall_seconds<0)
    throw std::invalid_argument("Invalid HT cycle/stationary budget");
  if (!std::isfinite(ht_guide_progress_.stall_seconds) || ht_guide_progress_.stall_seconds<=0 ||
      !std::isfinite(ht_guide_progress_.cooldown_seconds) || ht_guide_progress_.cooldown_seconds<=0)
    throw std::invalid_argument("Invalid XYtheta global guide memory parameters");
  if (!std::isfinite(ht_commitment_.stall_seconds) || ht_commitment_.stall_seconds<=0 ||
      !std::isfinite(ht_commitment_.cooldown_seconds) || ht_commitment_.cooldown_seconds<=0)
    throw std::invalid_argument("Invalid XYtheta goal memory parameters");
  RCLCPP_INFO(node_->get_logger(),"XYtheta configuration: headings=%d cell=%.3f step=%.3f heading_reserve_rad=%.3f search_s=%.3f cycle_search_s=%.3f",
    xytheta_config_.headings,xytheta_config_.cell,xytheta_config_.drive_step,ht_heading_margin_,
    xytheta_config_.max_search_seconds,ht_cycle_search_seconds_);
  for (double angle:turn_degrees)
    RCLCPP_INFO(node_->get_logger(),"XYtheta motion angle=%.3f deg (independent of heading bins)",angle);
}

bool LocalCoveragePlanner::SetHTGuide(const Eigen::Vector3d& guide,bool global,double now,int task_id) {
  const bool changed=!ht_guide_progress_.active ||
    (guide-Eigen::Vector3d(ht_guide_progress_.goal.x,ht_guide_progress_.goal.y,
                         ht_guide_progress_.goal.z)).head<2>().norm()>=ht_guide_progress_.identity_radius;
  if (!ht_guide_progress_.select({guide.x(),guide.y(),guide.z()},
      {robot_position_.x(),robot_position_.y(),robot_position_.z()},now,task_id)) return false;
  ht_global_guide_=Eigen::Vector3d(ht_guide_progress_.goal.x,ht_guide_progress_.goal.y,ht_guide_progress_.goal.z);
  ht_has_global_guide_=true;ht_guide_is_global_=global;
  if (changed) {
    ht_commitment_.reject(now);ht_previous_target_=-1;
    RCLCPP_INFO(node_->get_logger(),"HT guide selected: (%.2f,%.2f) global=%d remaining=%.2fm task=%d",
      ht_global_guide_.x(),ht_global_guide_.y(),global,ht_guide_progress_.best_distance,ht_guide_progress_.task_id);
  }
  return true;
}

int LocalCoveragePlanner::GetBoundaryViewpointIndex(
    const exploration_path_ns::ExplorationPath &global_path) {
  int boundary_viewpoint_index = robot_viewpoint_ind_;
  if (!global_path.nodes_.empty()) {
    if (viewpoint_manager_->InLocalPlanningHorizon(
            global_path.nodes_.front().position_)) {
      for (int i = 0; i < global_path.nodes_.size(); i++) {
        if (global_path.nodes_[i].type_ ==
                exploration_path_ns::NodeType::GLOBAL_VIEWPOINT ||
            global_path.nodes_[i].type_ ==
                exploration_path_ns::NodeType::HOME ||
            !viewpoint_manager_->InLocalPlanningHorizon(
                global_path.nodes_[i].position_)) {
          break;
        }
        boundary_viewpoint_index =
            viewpoint_manager_->GetNearestCandidateViewPointInd(
                global_path.nodes_[i].position_);
      }
    }
  }
  return boundary_viewpoint_index;
}

void LocalCoveragePlanner::GetBoundaryViewpointIndices(
    exploration_path_ns::ExplorationPath global_path) {
  start_viewpoint_ind_ = GetBoundaryViewpointIndex(global_path);
  global_path.Reverse();
  end_viewpoint_ind_ = GetBoundaryViewpointIndex(global_path);
}

void LocalCoveragePlanner::GetNavigationViewPointIndices(
    exploration_path_ns::ExplorationPath global_path,
    std::vector<int> &navigation_viewpoint_indices) {
  // Get start and end point
  robot_viewpoint_ind_ =
      viewpoint_manager_->GetNearestCandidateViewPointInd(robot_position_);
  lookahead_viewpoint_ind_ =
      viewpoint_manager_->GetNearestCandidateViewPointInd(lookahead_point_);
  if (!lookahead_point_update_ ||
      !viewpoint_manager_->InRange(lookahead_viewpoint_ind_)) {
    lookahead_viewpoint_ind_ = robot_viewpoint_ind_;
  }
  // Get connecting viewpoints to the global path
  GetBoundaryViewpointIndices(global_path);

  // Update the coverage with viewpoints that must visit
  navigation_viewpoint_indices.push_back(start_viewpoint_ind_);
  navigation_viewpoint_indices.push_back(end_viewpoint_ind_);
  navigation_viewpoint_indices.push_back(robot_viewpoint_ind_);
  navigation_viewpoint_indices.push_back(lookahead_viewpoint_ind_);
}

void LocalCoveragePlanner::UpdateViewPointCoveredPoint(
    std::vector<bool> &point_list, int viewpoint_index, bool use_array_ind) {
  for (const auto &point_ind : viewpoint_manager_->GetViewPointCoveredPointList(
           viewpoint_index, use_array_ind)) {
    MY_ASSERT(misc_utils_ns::InRange<bool>(point_list, point_ind));
    point_list[point_ind] = true;
  }
}
void LocalCoveragePlanner::UpdateViewPointCoveredFrontierPoint(
    std::vector<bool> &frontier_point_list, int viewpoint_index,
    bool use_array_ind) {
  for (const auto &point_ind :
       viewpoint_manager_->GetViewPointCoveredFrontierPointList(
           viewpoint_index, use_array_ind)) {
    MY_ASSERT(misc_utils_ns::InRange<bool>(frontier_point_list, point_ind));
    frontier_point_list[point_ind] = true;
  }
}

void LocalCoveragePlanner::EnqueueViewpointCandidates(
    std::vector<std::pair<int, int>> &cover_point_queue,
    std::vector<std::pair<int, int>> &frontier_queue,
    const std::vector<bool> &covered_point_list,
    const std::vector<bool> &covered_frontier_point_list,
    const std::vector<int> &selected_viewpoint_array_indices) {
  for (const auto &viewpoint_index :
       viewpoint_manager_->GetViewPointCandidateIndices()) {
    if (viewpoint_manager_->ViewPointVisited(viewpoint_index) ||
        !viewpoint_manager_->ViewPointInExploringCell(viewpoint_index)) {
      continue;
    }
    int viewpoint_array_index =
        viewpoint_manager_->GetViewPointArrayInd(viewpoint_index);
    if (std::find(selected_viewpoint_array_indices.begin(),
                  selected_viewpoint_array_indices.end(),
                  viewpoint_array_index) !=
        selected_viewpoint_array_indices.end()) {
      continue;
    }
    int covered_point_num = viewpoint_manager_->GetViewPointCoveredPointNum(
        covered_point_list, viewpoint_array_index, true);
    if (covered_point_num >= parameters_.kMinAddPointNum) {
      cover_point_queue.emplace_back(covered_point_num, viewpoint_index);
    } else if (use_frontier_) {
      int covered_frontier_point_num =
          viewpoint_manager_->GetViewPointCoveredFrontierPointNum(
              covered_frontier_point_list, viewpoint_array_index, true);
      if (covered_frontier_point_num >= parameters_.kMinAddFrontierPointNum) {
        frontier_queue.emplace_back(covered_frontier_point_num,
                                    viewpoint_index);
      }
    }
  }

  // Sort the queue
  std::sort(cover_point_queue.begin(), cover_point_queue.end(), SortPairInRev);
  if (use_frontier_) {
    std::sort(frontier_queue.begin(), frontier_queue.end(), SortPairInRev);
  }
  if(viewpoint_manager_->HT()->tareCoverage()) {
    // Read-only audit of the inputs and queues used by the unmodified native
    // selector. "No target" must be explainable without changing its order.
    int visited=0,other_cell=0,preselected=0,eligible=0,raw_gain=0,raw_frontier=0;
    for(const int id:viewpoint_manager_->GetViewPointCandidateIndices()) {
      if(viewpoint_manager_->ViewPointVisited(id)) {++visited;continue;}
      if(!viewpoint_manager_->ViewPointInExploringCell(id)) {++other_cell;continue;}
      const int array=viewpoint_manager_->GetViewPointArrayInd(id);
      if(std::find(selected_viewpoint_array_indices.begin(),selected_viewpoint_array_indices.end(),array)
          !=selected_viewpoint_array_indices.end()) {++preselected;continue;}
      ++eligible;
      raw_gain+=viewpoint_manager_->GetViewPointCoveredPointNum(id)>=parameters_.kMinAddPointNum;
      raw_frontier+=viewpoint_manager_->GetViewPointCoveredFrontierPointNum(id)>=parameters_.kMinAddFrontierPointNum;
    }
    RCLCPP_INFO(node_->get_logger(),
      "TARE_SELECTION candidates=%zu visited=%d other_cell=%d preselected=%d eligible=%d raw_gain=%d raw_frontier=%d virtual_points=%zu virtual_frontier=%zu queue=%zu queue_best=%d frontier_queue=%zu use_frontier=%d min_points=%d min_frontier=%d",
      viewpoint_manager_->GetViewPointCandidateIndices().size(),visited,other_cell,preselected,eligible,raw_gain,raw_frontier,
      static_cast<size_t>(std::count(covered_point_list.begin(),covered_point_list.end(),true)),
      static_cast<size_t>(std::count(covered_frontier_point_list.begin(),covered_frontier_point_list.end(),true)),
      cover_point_queue.size(),cover_point_queue.empty()?0:cover_point_queue.front().first,
      frontier_queue.size(),use_frontier_,parameters_.kMinAddPointNum,parameters_.kMinAddFrontierPointNum);
  }
}

void LocalCoveragePlanner::SelectViewPoint(
    const std::vector<std::pair<int, int>> &queue,
    const std::vector<bool> &covered,
    std::vector<int> &selected_viewpoint_indices, bool use_frontier) {
  if (use_frontier) {
    if (queue.empty() || queue[0].first < parameters_.kMinAddFrontierPointNum) {
      return;
    }
  } else {
    if (queue.empty() || queue[0].first < parameters_.kMinAddPointNum) {
      return;
    }
  }

  std::vector<bool> covered_copy;
  for (int i = 0; i < covered.size(); i++) {
    covered_copy.push_back(covered[i]);
  }
  std::vector<std::pair<int, int>> queue_copy;
  for (int i = 0; i < queue.size(); i++) {
    queue_copy.push_back(queue[i]);
  }

  int sample_range = 0;
  for (int i = 0; i < queue_copy.size(); i++) {
    if (use_frontier) {
      if (queue_copy[i].first >= parameters_.kMinAddFrontierPointNum) {
        sample_range++;
      }
    } else {
      if (queue_copy[i].first >= parameters_.kMinAddPointNum) {
        sample_range++;
      }
    }
  }

  sample_range =
      std::min(parameters_.kGreedyViewPointSampleRange, sample_range);
  std::random_device rd;
  std::mt19937 gen(rd());
  std::uniform_int_distribution<int> gen_next_queue_idx(0, sample_range - 1);
  int queue_idx = gen_next_queue_idx(gen);
  int cur_ind = queue_copy[queue_idx].second;

  while (true) {
    int cur_array_ind = viewpoint_manager_->GetViewPointArrayInd(cur_ind);
    if (use_frontier) {
      for (const auto &point_ind :
           viewpoint_manager_->GetViewPointCoveredFrontierPointList(
               cur_array_ind, true))

      {
        MY_ASSERT(misc_utils_ns::InRange<bool>(covered_copy, point_ind));
        if (!covered_copy[point_ind]) {
          covered_copy[point_ind] = true;
        }
      }
    } else {
      for (const auto &point_ind :
           viewpoint_manager_->GetViewPointCoveredPointList(cur_array_ind,
                                                            true)) {
        MY_ASSERT(misc_utils_ns::InRange<bool>(covered_copy, point_ind));
        if (!covered_copy[point_ind]) {
          covered_copy[point_ind] = true;
        }
      }
    }
    selected_viewpoint_indices.push_back(cur_ind);
    queue_copy.erase(queue_copy.begin() + queue_idx);

    // Update the queue
    for (int i = 0; i < queue_copy.size(); i++) {
      int add_point_num = 0;
      int ind = queue_copy[i].second;
      int array_ind = viewpoint_manager_->GetViewPointArrayInd(ind);
      if (use_frontier) {
        for (const auto &point_ind :
             viewpoint_manager_->GetViewPointCoveredFrontierPointList(array_ind,
                                                                      true)) {
          MY_ASSERT(misc_utils_ns::InRange<bool>(covered_copy, point_ind));
          if (!covered_copy[point_ind]) {
            add_point_num++;
          }
        }
      } else {
        for (const auto &point_ind :
             viewpoint_manager_->GetViewPointCoveredPointList(array_ind,
                                                              true)) {
          MY_ASSERT(misc_utils_ns::InRange<bool>(covered_copy, point_ind));
          if (!covered_copy[point_ind]) {
            add_point_num++;
          }
        }
      }

      queue_copy[i].first = add_point_num;
    }

    std::sort(queue_copy.begin(), queue_copy.end(), SortPairInRev);

    if (queue_copy.empty() ||
        queue_copy[0].first < parameters_.kMinAddPointNum) {
      break;
    }
    if (use_frontier) {
      if (queue_copy.empty() ||
          queue_copy[0].first < parameters_.kMinAddFrontierPointNum) {
        break;
      }
    }

    // Randomly select the next point
    int sample_range = 0;
    for (int i = 0; i < queue.size(); i++) {
      if (use_frontier) {
        if (queue[i].first >= parameters_.kMinAddFrontierPointNum) {
          sample_range++;
        }
      } else {
        if (queue[i].first >= parameters_.kMinAddPointNum) {
          sample_range++;
        }
      }
    }
    sample_range =
        std::min(parameters_.kGreedyViewPointSampleRange, sample_range);
    std::uniform_int_distribution<int> gen_next_queue_idx(0, sample_range - 1);
    queue_idx = gen_next_queue_idx(gen);
    cur_ind = queue_copy[queue_idx].second;
  }
}

void LocalCoveragePlanner::SelectViewPointFromFrontierQueue(
    std::vector<std::pair<int, int>> &frontier_queue,
    std::vector<bool> &frontier_covered,
    std::vector<int> &selected_viewpoint_indices) {
  if (use_frontier_ && !frontier_queue.empty() &&
      frontier_queue[0].first > parameters_.kMinAddFrontierPointNum) {
    // Update the frontier queue
    for (const auto &ind : selected_viewpoint_indices) {
      UpdateViewPointCoveredFrontierPoint(frontier_covered, ind);
    }
    for (int i = 0; i < frontier_queue.size(); i++) {
      int ind = frontier_queue[i].second;
      int covered_frontier_point_num =
          viewpoint_manager_->GetViewPointCoveredFrontierPointNum(
              frontier_covered, ind);
      frontier_queue[i].first = covered_frontier_point_num;
    }
    std::sort(frontier_queue.begin(), frontier_queue.end(), SortPairInRev);
    SelectViewPoint(frontier_queue, frontier_covered,
                    selected_viewpoint_indices, true);
  }
}

exploration_path_ns::ExplorationPath LocalCoveragePlanner::SolveTSP(
    const std::vector<int> &selected_viewpoint_indices,
    std::vector<int> &ordered_viewpoint_indices)

{
  if (viewpoint_manager_->HT()->tareCoverage()) { ++tare_tsp_calls_; return SolveTareTSP(selected_viewpoint_indices, ordered_viewpoint_indices); }

  if (viewpoint_manager_->HT()->enabled())
    return SolveHTTSP(selected_viewpoint_indices, ordered_viewpoint_indices);
  // nav_msgs::msg::Path tsp_path;
  exploration_path_ns::ExplorationPath tsp_path;

  if (selected_viewpoint_indices.empty()) {
    return tsp_path;
  }

  // Get start and end index
  int start_ind = selected_viewpoint_indices.size() - 1;
  int end_ind = selected_viewpoint_indices.size() - 1;
  int robot_ind = 0;
  int lookahead_ind = 0;

  for (int i = 0; i < selected_viewpoint_indices.size(); i++) {
    if (selected_viewpoint_indices[i] == start_viewpoint_ind_) {
      start_ind = i;
    }
    if (selected_viewpoint_indices[i] == end_viewpoint_ind_) {
      end_ind = i;
    }
    if (selected_viewpoint_indices[i] == robot_viewpoint_ind_) {
      robot_ind = i;
    }
    if (selected_viewpoint_indices[i] == lookahead_viewpoint_ind_) {
      lookahead_ind = i;
    }
  }

  bool has_start_end_dummy = start_ind != end_ind;
  bool has_robot_lookahead_dummy = robot_ind != lookahead_ind;

  // Get distance matrix
  int node_size;
  if (has_start_end_dummy && has_robot_lookahead_dummy) {
    node_size = selected_viewpoint_indices.size() + 2;
  } else if (has_start_end_dummy || has_robot_lookahead_dummy) {
    node_size = selected_viewpoint_indices.size() + 1;
  } else {
    node_size = selected_viewpoint_indices.size();
  }
  misc_utils_ns::Timer find_path_timer("find path");
  find_path_timer.Start();
  std::vector<std::vector<int>> distance_matrix(node_size,
                                                std::vector<int>(node_size, 0));
  std::vector<int> tmp;
  for (int i = 0; i < selected_viewpoint_indices.size(); i++) {
    int from_ind = selected_viewpoint_indices[i];
    // int from_graph_idx = graph_index_map_[from_ind];
    for (int j = 0; j < i; j++) {
      int to_ind = selected_viewpoint_indices[j];
      nav_msgs::msg::Path path =
          viewpoint_manager_->GetViewPointShortestPath(from_ind, to_ind);
      double path_length = misc_utils_ns::GetPathLength(path);
      //   int to_graph_idx = graph_index_map_[to_ind];
      //   double path_length =
      //       misc_utils_ns::AStarSearch(candidate_viewpoint_graph_,
      //       candidate_viewpoint_dist_,
      //                                  candidate_viewpoint_position_,
      //                                  from_graph_idx, to_graph_idx, false,
      //                                  tmp);
      distance_matrix[i][j] = static_cast<int>(10 * path_length);
    }
  }

  for (int i = 0; i < selected_viewpoint_indices.size(); i++) {
    for (int j = i + 1; j < selected_viewpoint_indices.size(); j++) {
      distance_matrix[i][j] = distance_matrix[j][i];
    }
  }

  // Add a dummy node to connect the start and end nodes
  if (has_start_end_dummy && has_robot_lookahead_dummy) {
    int start_end_dummy_node_ind = node_size - 1;
    int robot_lookahead_dummy_node_ind = node_size - 2;
    for (int i = 0; i < selected_viewpoint_indices.size(); i++) {
      if (i == start_ind || i == end_ind) {
        distance_matrix[i][start_end_dummy_node_ind] = 0;
        distance_matrix[start_end_dummy_node_ind][i] = 0;
      } else {
        distance_matrix[i][start_end_dummy_node_ind] = 9999;
        distance_matrix[start_end_dummy_node_ind][i] = 9999;
      }
      if (i == robot_ind || i == lookahead_ind) {
        distance_matrix[i][robot_lookahead_dummy_node_ind] = 0;
        distance_matrix[robot_lookahead_dummy_node_ind][i] = 0;
      } else {
        distance_matrix[i][robot_lookahead_dummy_node_ind] = 9999;
        distance_matrix[robot_lookahead_dummy_node_ind][i] = 9999;
      }
    }

    distance_matrix[start_end_dummy_node_ind][robot_lookahead_dummy_node_ind] =
        9999;
    distance_matrix[robot_lookahead_dummy_node_ind][start_end_dummy_node_ind] =
        9999;
  } else if (has_start_end_dummy) {
    int end_node_ind = node_size - 1;
    for (int i = 0; i < selected_viewpoint_indices.size(); i++) {
      if (i == start_ind || i == end_ind) {
        distance_matrix[i][end_node_ind] = 0;
        distance_matrix[end_node_ind][i] = 0;
      } else {
        distance_matrix[i][end_node_ind] = 9999;
        distance_matrix[end_node_ind][i] = 9999;
      }
    }
  } else if (has_robot_lookahead_dummy) {
    int end_node_ind = node_size - 1;
    for (int i = 0; i < selected_viewpoint_indices.size(); i++) {
      if (i == robot_ind || i == lookahead_ind) {
        distance_matrix[i][end_node_ind] = 0;
        distance_matrix[end_node_ind][i] = 0;
      } else {
        distance_matrix[i][end_node_ind] = 9999;
        distance_matrix[end_node_ind][i] = 9999;
      }
    }
  }

  find_path_timer.Stop(false);
  find_path_runtime_ += find_path_timer.GetDuration(kRuntimeUnit);

  misc_utils_ns::Timer tsp_timer("tsp");
  tsp_timer.Start();

  tsp_solver_ns::DataModel data;
  data.distance_matrix = distance_matrix;
  data.depot = start_ind;

  tsp_solver_ns::TSPSolver tsp_solver(data);
  tsp_solver.Solve();

  std::vector<int> path_index;
  if (has_start_end_dummy) {
    tsp_solver.getSolutionNodeIndex(path_index, true);
  } else {
    tsp_solver.getSolutionNodeIndex(path_index, false);
  }

  // Get rid of the dummy node connecting the robot and lookahead point
  for (int i = 0; i < path_index.size(); i++) {
    if (path_index[i] >= selected_viewpoint_indices.size() ||
        path_index[i] < 0) {
      path_index.erase(path_index.begin() + i);
      i--;
    }
  }

  ordered_viewpoint_indices.clear();
  for (int i = 0; i < path_index.size(); i++) {
    ordered_viewpoint_indices.push_back(
        selected_viewpoint_indices[path_index[i]]);
  }

  // Add the end node index
  if (start_ind == end_ind && !path_index.empty()) {
    path_index.push_back(path_index[0]);
  }

  tsp_timer.Stop(false);
  tsp_runtime_ += tsp_timer.GetDuration(kRuntimeUnit);

  if (path_index.size() > 1) {
    int cur_ind;
    int next_ind;
    int from_graph_idx;
    int to_graph_idx;

    for (int i = 0; i < path_index.size() - 1; i++) {
      cur_ind = selected_viewpoint_indices[path_index[i]];
      next_ind = selected_viewpoint_indices[path_index[i + 1]];

      //   from_graph_idx = graph_index_map_[cur_ind];
      //   to_graph_idx = graph_index_map_[next_ind];

      // Add viewpoint node
      // int cur_array_ind = grid_->GetArrayInd(cur_ind);
      // geometry_msgs::msg::Point cur_node_position =
      // viewpoints_[cur_array_ind].GetPosition();
      geometry_msgs::msg::Point cur_node_position =
          viewpoint_manager_->GetViewPointPosition(cur_ind);
      exploration_path_ns::Node cur_node(
          cur_node_position, exploration_path_ns::NodeType::LOCAL_VIEWPOINT);
      cur_node.local_viewpoint_ind_ = cur_ind;
      if (cur_ind == robot_viewpoint_ind_) {
        cur_node.type_ = exploration_path_ns::NodeType::ROBOT;
      } else if (cur_ind == lookahead_viewpoint_ind_) {
        int covered_point_num =
            viewpoint_manager_->GetViewPointCoveredPointNum(cur_ind);
        int covered_frontier_num =
            viewpoint_manager_->GetViewPointCoveredFrontierPointNum(cur_ind);
        if (covered_point_num > parameters_.kMinAddPointNum ||
            covered_frontier_num > parameters_.kMinAddFrontierPointNum) {
          cur_node.type_ = exploration_path_ns::NodeType::LOCAL_VIEWPOINT;
        } else {
          cur_node.type_ = exploration_path_ns::NodeType::LOOKAHEAD_POINT;
        }
      } else if (cur_ind == start_viewpoint_ind_) {
        cur_node.type_ = exploration_path_ns::NodeType::LOCAL_PATH_START;
      } else if (cur_ind == end_viewpoint_ind_) {
        cur_node.type_ = exploration_path_ns::NodeType::LOCAL_PATH_END;
      }
      tsp_path.Append(cur_node);

      nav_msgs::msg::Path path_between_viewpoints =
          viewpoint_manager_->GetViewPointShortestPath(cur_ind, next_ind);

      //   std::vector<int> path_graph_indices;
      //   misc_utils_ns::AStarSearch(candidate_viewpoint_graph_,
      //   candidate_viewpoint_dist_, candidate_viewpoint_position_,
      //                              from_graph_idx, to_graph_idx, true,
      //                              path_graph_indices);
      // Add viapoint nodes;
      //   if (path_graph_indices.size() > 2)
      if (path_between_viewpoints.poses.size() > 2) {
        // for (int j = 1; j < path_graph_indices.size() - 1; j++)
        for (int j = 1; j < path_between_viewpoints.poses.size() - 1; j++) {
          //   int graph_idx = path_graph_indices[j];
          //   int ind = candidate_indices_[graph_idx];
          exploration_path_ns::Node node;
          node.type_ = exploration_path_ns::NodeType::LOCAL_VIA_POINT;
          node.local_viewpoint_ind_ = -1;
          //   geometry_msgs::msg::Point node_position =
          //   viewpoint_manager_->GetViewPointPosition(ind); node.position_.x()
          //   = node_position.x; node.position_.y() = node_position.y;
          //   node.position_.z() = node_position.z;
          node.position_.x() = path_between_viewpoints.poses[j].pose.position.x;
          node.position_.y() = path_between_viewpoints.poses[j].pose.position.y;
          node.position_.z() = path_between_viewpoints.poses[j].pose.position.z;
          tsp_path.Append(node);
        }
      }

      geometry_msgs::msg::Point next_node_position =
          viewpoint_manager_->GetViewPointPosition(next_ind);
      exploration_path_ns::Node next_node(
          next_node_position, exploration_path_ns::NodeType::LOCAL_VIEWPOINT);
      next_node.local_viewpoint_ind_ = next_ind;
      if (next_ind == robot_viewpoint_ind_) {
        next_node.type_ = exploration_path_ns::NodeType::ROBOT;
      } else if (next_ind == lookahead_viewpoint_ind_) {
        next_node.type_ = exploration_path_ns::NodeType::LOOKAHEAD_POINT;
      } else if (next_ind == start_viewpoint_ind_) {
        next_node.type_ = exploration_path_ns::NodeType::LOCAL_PATH_START;
      } else if (next_ind == end_viewpoint_ind_) {
        next_node.type_ = exploration_path_ns::NodeType::LOCAL_PATH_END;
      }
      tsp_path.Append(next_node);
    }
  }

  return tsp_path;
}

exploration_path_ns::ExplorationPath
LocalCoveragePlanner::SolveLocalCoverageProblem(
    const exploration_path_ns::ExplorationPath &global_path,
    int uncovered_point_num, int uncovered_frontier_point_num, bool exploration_finished) {
  if (viewpoint_manager_->HT()->xythetaExploration(exploration_finished))
    return SolveXYThetaExploration(global_path, uncovered_point_num, uncovered_frontier_point_num);
  if (viewpoint_manager_->HT()->tareCoverage()) {
    ht_output_path_.poses.clear();
    const auto before=tare_tsp_calls_;
    auto route=SolveTareCoverageProblem(global_path, uncovered_point_num, uncovered_frontier_point_num);
    std_msgs::msg::String order;order.data="[";
    for(size_t i=0;i<last_selected_viewpoint_indices_.size();++i) {
      if(i) order.data+=",";order.data+=std::to_string(last_selected_viewpoint_indices_[i]);
    }
    order.data+="]";tare_order_pub_->publish(order);
    RCLCPP_INFO(node_->get_logger(),"TARE_COVERAGE native=1 tsp_calls=%lu iterations=%d selected=%zu route_nodes=%zu route_length=%.3f complete=%d",
      static_cast<unsigned long>(tare_tsp_calls_-before),parameters_.kLocalPathOptimizationItrMax,
      last_selected_viewpoint_indices_.size(),route.nodes_.size(),route.GetLength(),local_coverage_complete_);
    return route;
  }

  exploration_path_ns::ExplorationPath local_path;

  find_path_runtime_ = 0;
  viewpoint_sampling_runtime_ = 0;
  tsp_runtime_ = 0;

  local_coverage_complete_ = false;
  completion_audit_ = {};
  ht_output_path_.poses.clear();
  ht_output_target_=-1;

  misc_utils_ns::Timer find_path_timer("find path");
  find_path_timer.Start();

  std::vector<int> navigation_viewpoint_indices;
  GetNavigationViewPointIndices(global_path, navigation_viewpoint_indices);

  if (viewpoint_manager_->HT()->enabled()) {
    const double now=node_->now().seconds();
    const ht_cost_ns::Point robot{robot_position_.x(),robot_position_.y(),robot_position_.z()};
    ht_visits_.observe(robot);
    if (ht_commitment_.active && ht_cost_ns::TargetCommitment::distance(robot,ht_commitment_.goal)<=ht_commitment_.reached)
      ++ht_visits_.entries[ht_cost_ns::ExplorationVisits::cell(ht_commitment_.goal)];
    ht_commitment_.observe(robot,now);
    const auto progress=ht_guide_progress_.observe(robot,now,viewpoint_manager_->HT()->ready());
    if (progress==ht_cost_ns::GuideProgress::Event::Stalled) {
      RCLCPP_WARN(node_->get_logger(),
        "HT global guide stalled: (%.2f,%.2f), best_remaining=%.2fm idle=%.1fs stationary=%.1fs; cooldown=%.1fs and release local goal",
        ht_global_guide_.x(),ht_global_guide_.y(),ht_guide_progress_.best_distance,
        ht_guide_progress_.idle_seconds,ht_guide_progress_.stationary_seconds,ht_guide_progress_.cooldown_seconds);
      ht_commitment_.reject(now);ht_previous_target_=-1;
    }
    if (progress!=ht_cost_ns::GuideProgress::Event::None) ht_has_global_guide_=false;
    bool guide_present=false,has_global_destination=false;
    for (const auto& n:global_path.nodes_) {
      if (n.type_!=exploration_path_ns::NodeType::GLOBAL_VIEWPOINT) continue;
      if ((n.position_-robot_position_).head<2>().norm()>1.0 &&
          !ht_guide_progress_.cooling({n.position_.x(),n.position_.y(),n.position_.z()},now))
        has_global_destination=true;
      if ((n.position_-ht_global_guide_).head<2>().norm()<ht_guide_progress_.identity_radius)
        guide_present=true;
    }
    const bool task_pending=ht_guide_progress_.taskStillPending(guide_present,ht_global_task_pending_);
    if (ht_has_global_guide_ && ht_guide_is_global_) {
      RCLCPP_INFO(node_->get_logger(),
        "HT_GUIDE_TASK task=%d in_tour=%d pending=%d idle=%.3f goal=(%.6f,%.6f)",
        ht_guide_progress_.task_id,guide_present,task_pending,ht_guide_progress_.idle_seconds,
        ht_global_guide_.x(),ht_global_guide_.y());
    }
    // Keep a pending world task through delegation to local planning. The
    // independent progress watchdog above still releases stalled guides.
    // Bootstrap guides have no task identity and may be promoted as before.
    if ((ht_guide_is_global_ && !task_pending) ||
        (!ht_guide_is_global_ && has_global_destination)) {
      ht_has_global_guide_=false;ht_guide_progress_.active=false;
    }
    if (!ht_has_global_guide_) {
      double best_distance=std::numeric_limits<double>::infinity();
      int selected_task=-1;
      for (const auto& n:global_path.nodes_) {
        if (n.type_!=exploration_path_ns::NodeType::GLOBAL_VIEWPOINT) continue;
        const double d=(n.position_-robot_position_).head<2>().norm();
        const ht_cost_ns::Point p{n.position_.x(),n.position_.y(),n.position_.z()};
        if (d>1.0 && d<best_distance && !ht_guide_progress_.cooling(p,now)) {
          best_distance=d;ht_global_guide_=n.position_;selected_task=n.global_subspace_index_;
        }
      }
      if (std::isfinite(best_distance)) SetHTGuide(ht_global_guide_,true,now,selected_task);
      if (!ht_has_global_guide_) {
        int boundary=-1;double nearest=std::numeric_limits<double>::infinity();
        for (int id:navigation_viewpoint_indices) {
          if (!viewpoint_manager_->InRange(id)) continue;
          const auto p=viewpoint_manager_->GetViewPointPosition(id);
          const double d=std::hypot(p.x-robot_position_.x(),p.y-robot_position_.y());
          if (d>xytheta_config_.max_radius && d<nearest &&
              !ht_guide_progress_.cooling({p.x,p.y,p.z},now)) {nearest=d;boundary=id;}
        }
        if (boundary>=0) {
          const auto p=viewpoint_manager_->GetViewPointPosition(boundary);
          SetHTGuide(Eigen::Vector3d(p.x,p.y,p.z),false,now);
        }
      }
    }
  }

  find_path_timer.Stop(false);
  find_path_runtime_ += find_path_timer.GetDuration(kRuntimeUnit);

  // Sampling viewpoints
  misc_utils_ns::Timer viewpoint_sampling_timer("viewpoint sampling");
  viewpoint_sampling_timer.Start();

  std::vector<bool> covered(uncovered_point_num, false);
  std::vector<bool> frontier_covered(uncovered_frontier_point_num, false);

  std::vector<int> pre_selected_viewpoint_array_indices;
  std::vector<int> reused_viewpoint_indices;
  for (auto &viewpoint_array_ind : last_selected_viewpoint_array_indices_) {
    if (viewpoint_manager_->ViewPointVisited(viewpoint_array_ind, true) ||
        !viewpoint_manager_->IsViewPointCandidate(viewpoint_array_ind, true)) {
      continue;
    }
    int covered_point_num = viewpoint_manager_->GetViewPointCoveredPointNum(
        covered, viewpoint_array_ind, true);
    if (covered_point_num >= parameters_.kMinAddPointNum) {
      reused_viewpoint_indices.push_back(
          viewpoint_manager_->GetViewPointInd(viewpoint_array_ind));
    } else if (use_frontier_) {
      int covered_frontier_point_num =
          viewpoint_manager_->GetViewPointCoveredFrontierPointNum(
              frontier_covered, viewpoint_array_ind, true);
      if (covered_frontier_point_num >= parameters_.kMinAddFrontierPointNum) {
        reused_viewpoint_indices.push_back(
            viewpoint_manager_->GetViewPointInd(viewpoint_array_ind));
      }
    }
  }

  for (const auto &ind : reused_viewpoint_indices) {
    int viewpoint_array_ind = viewpoint_manager_->GetViewPointArrayInd(ind);
    pre_selected_viewpoint_array_indices.push_back(viewpoint_array_ind);
  }
  for (const auto &ind : navigation_viewpoint_indices) {
    int array_ind = viewpoint_manager_->GetViewPointArrayInd(ind);
    pre_selected_viewpoint_array_indices.push_back(array_ind);
  }

  // Update coverage
  for (auto &viewpoint_array_ind : pre_selected_viewpoint_array_indices) {
    // Update covered points and frontiers
    UpdateViewPointCoveredPoint(covered, viewpoint_array_ind, true);
    if (use_frontier_) {
      UpdateViewPointCoveredFrontierPoint(frontier_covered, viewpoint_array_ind,
                                          true);
    }
  }

  // Enqueue candidate viewpoints
  std::vector<std::pair<int, int>> queue;
  std::vector<std::pair<int, int>> frontier_queue;
  EnqueueViewpointCandidates(queue, frontier_queue, covered, frontier_covered,
                             pre_selected_viewpoint_array_indices);
  completion_audit_.navigation=navigation_viewpoint_indices.size();
  completion_audit_.reused=reused_viewpoint_indices.size();
  completion_audit_.queue=queue.size();
  completion_audit_.queue_best=queue.empty()?0:queue.front().first;
  completion_audit_.frontier_queue=frontier_queue.size();
  completion_audit_.virtually_covered=std::count(covered.begin(),covered.end(),true);
  completion_audit_.virtually_covered_frontier=std::count(frontier_covered.begin(),frontier_covered.end(),true);
  completion_audit_.min_points=parameters_.kMinAddPointNum;
  completion_audit_.min_frontier=parameters_.kMinAddFrontierPointNum;
  for (int id:viewpoint_manager_->GetViewPointCandidateIndices()) {
    if (viewpoint_manager_->ViewPointVisited(id) || !viewpoint_manager_->ViewPointInExploringCell(id)) continue;
    completion_audit_.raw_gain_candidates+=viewpoint_manager_->GetViewPointCoveredPointNum(id)>=parameters_.kMinAddPointNum;
    completion_audit_.raw_frontier_candidates+=viewpoint_manager_->GetViewPointCoveredFrontierPointNum(id)>=parameters_.kMinAddFrontierPointNum;
  }

  viewpoint_sampling_timer.Stop(false, kRuntimeUnit);
  viewpoint_sampling_runtime_ +=
      viewpoint_sampling_timer.GetDuration(kRuntimeUnit);

  std::vector<int> ordered_viewpoint_indices;
  if (!queue.empty() && queue[0].first > parameters_.kMinAddPointNum) {
    double min_path_length = DBL_MAX;
    const int iterations=viewpoint_manager_->HT()->enabled() ? 1 : parameters_.kLocalPathOptimizationItrMax;
    for (int itr = 0; itr < iterations; itr++) {
      std::vector<int> selected_viewpoint_indices_itr;

      // Select from the queue
      misc_utils_ns::Timer select_viewpoint_timer("select viewpoints");
      select_viewpoint_timer.Start();
      SelectViewPoint(queue, covered, selected_viewpoint_indices_itr, false);
      SelectViewPointFromFrontierQueue(frontier_queue, frontier_covered,
                                       selected_viewpoint_indices_itr);

      // Add viewpoints from last planning cycle
      for (const auto &ind : reused_viewpoint_indices) {
        selected_viewpoint_indices_itr.push_back(ind);
      }
      // Add viewpoints for navigation
      for (const auto &ind : navigation_viewpoint_indices) {
        selected_viewpoint_indices_itr.push_back(ind);
      }

      misc_utils_ns::UniquifyIntVector(selected_viewpoint_indices_itr);

      select_viewpoint_timer.Stop(false, kRuntimeUnit);
      viewpoint_sampling_runtime_ +=
          select_viewpoint_timer.GetDuration(kRuntimeUnit);

      // Solve the TSP problem
      exploration_path_ns::ExplorationPath local_path_itr;
      local_path_itr =
          SolveTSP(selected_viewpoint_indices_itr, ordered_viewpoint_indices);

      double path_length = viewpoint_manager_->HT()->enabled() ? ht_last_cost_ : local_path_itr.GetLength();
      if (!local_path_itr.nodes_.empty() && path_length < min_path_length)

      {
        min_path_length = path_length;
        local_path = local_path_itr;
        last_selected_viewpoint_indices_ = ordered_viewpoint_indices;
        if (viewpoint_manager_->HT()->enabled()) {
          ht_output_path_=ht_candidate_path_;
          ht_output_target_=ht_candidate_target_;
        }
      }
    }
  } else {
    misc_utils_ns::Timer select_viewpoint_timer("viewpoint sampling");
    select_viewpoint_timer.Start();

    // std::cout << "entering tsp routine" << std::endl;
    std::vector<int> selected_viewpoint_indices_itr;

    // Add viewpoints from last planning cycle
    for (const auto &ind : reused_viewpoint_indices) {
      selected_viewpoint_indices_itr.push_back(ind);
    }
    SelectViewPointFromFrontierQueue(frontier_queue, frontier_covered,
                                     selected_viewpoint_indices_itr);

    if (selected_viewpoint_indices_itr.empty()) {
      local_coverage_complete_ = true;
    }

    // Add viewpoints for navigation
    for (const auto &ind : navigation_viewpoint_indices) {
      selected_viewpoint_indices_itr.push_back(ind);
    }

    misc_utils_ns::UniquifyIntVector(selected_viewpoint_indices_itr);

    select_viewpoint_timer.Stop(false, kRuntimeUnit);
    viewpoint_sampling_runtime_ +=
        select_viewpoint_timer.GetDuration(kRuntimeUnit);

    local_path =
        SolveTSP(selected_viewpoint_indices_itr, ordered_viewpoint_indices);
    if (viewpoint_manager_->HT()->enabled()) {
      ht_output_path_=ht_candidate_path_;
      ht_output_target_=ht_candidate_target_;
    }

    last_selected_viewpoint_indices_ = ordered_viewpoint_indices;
  }

  last_selected_viewpoint_array_indices_.clear();
  for (const auto &ind : last_selected_viewpoint_indices_) {
    int array_ind = viewpoint_manager_->GetViewPointArrayInd(ind);
    last_selected_viewpoint_array_indices_.push_back(array_ind);
  }

  int viewpoint_num = viewpoint_manager_->GetViewPointNum();
  for (int i = 0; i < viewpoint_num; i++) {
    viewpoint_manager_->SetViewPointSelected(i, false, true);
  }
  for (const auto &viewpoint_index : last_selected_viewpoint_indices_) {
    if (viewpoint_index != robot_viewpoint_ind_ &&
        viewpoint_index != start_viewpoint_ind_ &&
        viewpoint_index != end_viewpoint_ind_ &&
        viewpoint_index != lookahead_viewpoint_ind_) {
      viewpoint_manager_->SetViewPointSelected(viewpoint_index, true);
    }
  }
  if (ht_output_target_>=0) ht_previous_target_=ht_output_target_;
  completion_audit_.output_target=ht_output_target_;
  if (ht_output_target_>=0) {
    completion_audit_.output_gain=viewpoint_manager_->GetViewPointCoveredPointNum(ht_output_target_);
    completion_audit_.output_frontier=viewpoint_manager_->GetViewPointCoveredFrontierPointNum(ht_output_target_);
  }
  if (ht_output_target_>=0 && viewpoint_manager_->HT()->enabled()) {
    const auto p=viewpoint_manager_->GetViewPointPosition(ht_output_target_);
    ht_commitment_.commit({p.x,p.y,p.z},
      {robot_position_.x(),robot_position_.y(),robot_position_.z()},node_->now().seconds(),
      viewpoint_manager_->GetViewPointCoveredPointNum(ht_output_target_)>0 ||
      viewpoint_manager_->GetViewPointCoveredFrontierPointNum(ht_output_target_)>0);
  }
  return local_path;
}

bool LocalCoveragePlanner::XYThetaCollision(ht_cost_ns::Pose2 pose, double speed) const {
  const Eigen::Vector3d p(pose.x, pose.y, robot_position_.z());
  return !viewpoint_manager_->InContinuousPlanningHorizon(p) ||
      viewpoint_manager_->InCollisionAtPose(p, std::abs(speed) > 1e-9 ? ht_tracking_margin_ : 0.);
}

exploration_path_ns::ExplorationPath LocalCoveragePlanner::SolveXYThetaExploration(
    const exploration_path_ns::ExplorationPath& global_path, int surfaces, int frontiers) {
  using namespace exploration_path_ns;
  const auto started = std::chrono::steady_clock::now();
  const auto ht = viewpoint_manager_->HT();
  if (!xytheta_exploration_) {
    auto planner = std::make_shared<ht_cost_ns::XYThetaExploration>();
    planner->graph.planner = xytheta_config_;
    planner->graph.planner.try_direct_connection = true;
    planner->graph.heading_reserve_margin = ht_heading_margin_;
    planner->cycle_seconds = ht_cycle_search_seconds_;
    planner->scoring.strategy = ht_cost_ns::executionStrategy(
        node_->declare_parameter<std::string>("ht_xytheta_strategy", "DIRECTIONAL_XYTHETA"));
    planner->scoring.area_proxy_gain_per_missing_cell =
        node_->declare_parameter<double>("ht_xytheta_area_proxy_gain", 4.0);
    planner->scoring.lambda = node_->declare_parameter<double>("ht_xytheta_lambda", 0.5);
    planner->scoring.observation_seconds =
        node_->declare_parameter<double>("ht_xytheta_observation_seconds", 1.5);
    planner->observation.sensor_height_m =
        node_->declare_parameter<double>("ht_xytheta_sensor_height_m", 0.65);
    node_->get_parameter("kSensorRange", planner->observation.max_sensor_range_m);
    xytheta_exploration_ = std::move(planner);
  }
  ClearHTPath();
  last_selected_viewpoint_indices_.clear();
  last_selected_viewpoint_array_indices_.clear();
  for (int i = 0; i < viewpoint_manager_->GetViewPointNum(); ++i)
    viewpoint_manager_->SetViewPointSelected(i, false, true);
  start_viewpoint_ind_ = end_viewpoint_ind_ = robot_viewpoint_ind_ = -1;
  viewpoint_sampling_runtime_ = tsp_runtime_ = 0;
  const ht_cost_ns::Pose2 robot{robot_position_.x(), robot_position_.y(), robot_yaw_};
  const auto frame = ht->explorationSnapshot();
  std::vector<ht_cost_ns::CandidateInput> candidates;
  std::vector<int> delegated;
  const bool coverage_empty = surfaces == 0 && (!use_frontier_ || frontiers == 0);
  if (frame && !coverage_empty)
    candidates = ht_cost_ns::tareExplorationCandidates(
        *viewpoint_manager_, robot, *frame->map, xytheta_config_, surfaces, frontiers, use_frontier_, &delegated);
  auto navigation = [&]() {
    ht_cost_ns::TareNavigation nav;
    auto& views = *viewpoint_manager_;
    robot_viewpoint_ind_ = views.GetNearestCandidateViewPointInd(robot_position_);
    auto connected = [&](int id) {
      if (id == robot_viewpoint_ind_ || !views.InRange(id) || !views.IsViewPointCandidate(id) ||
          !views.InRange(robot_viewpoint_ind_) || !views.IsViewPointCandidate(robot_viewpoint_ind_))
        return;
      const auto path = views.GetViewPointShortestPath(robot_viewpoint_ind_, id);
      if (path.poses.size() < 2) return;
      std::vector<ht_cost_ns::Point> route;
      for (const auto& pose : path.poses) {
        const auto& p = pose.pose.position;
        route.push_back({p.x, p.y, p.z});
      }
      nav.routes.push_back(std::move(route));
    };
    // GridWorld can delegate an exploring cell to the viewpoint graph
    // before its destination fits the smaller HT window.
    nav.pending = !delegated.empty();
    for (int id : delegated) {
      connected(id);
      if (!nav.routes.empty()) break;
    }
    const auto& nodes = global_path.nodes_;
    if (nodes.empty()) return nav;
    // HOME belongs exclusively to TARE's return path, including its mirror.
    for (const auto& n : nodes) {
      if (n.type_ == NodeType::HOME) return nav;
      if (!n.position_.allFinite()) { nav.pending = true; return nav; }
    }
    GetBoundaryViewpointIndices(global_path);
    auto direction = [&](bool reverse, int boundary) {
      std::vector<ht_cost_ns::Point> route;
      for (size_t i = 0; i < nodes.size(); ++i) {
        const auto& n = nodes[reverse ? nodes.size() - 1 - i : i];
        const auto& p = n.position_;
        route.push_back({p.x(), p.y(), p.z()});
        if (n.type_ != NodeType::GLOBAL_VIEWPOINT ||
            (p - robot_position_).head<2>().norm() <= xytheta_config_.goal_radius) continue;
        nav.pending = true;
        // Preserve the graph route to a valid boundary when available.
        // A sparse global edge may also cross the whole local window.
        connected(boundary);
        nav.routes.push_back(std::move(route));
        return;
      }
    };
    direction(false, start_viewpoint_ind_);
    if (nodes.size() > 2 && (nodes.front().position_ - nodes.back().position_).norm() < .01)
      direction(true, end_viewpoint_ind_);
    return nav;
  };
  auto& planner = *xytheta_exploration_;
  const bool selected = planner.plan(frame.get(), robot, candidates, node_->now().seconds(),
      [this](auto p, double v) { return XYThetaCollision(p, v); }, ht_execution_failures_, navigation);
  find_path_runtime_ = static_cast<int>(std::chrono::duration_cast<std::chrono::microseconds>(
      std::chrono::steady_clock::now() - started).count());
  // A failed search or a missing retreat must not trigger return-home.
  local_coverage_complete_ = coverage_empty && planner.reason() == "XYTHETA_NO_LOCAL_CANDIDATES";
  const auto& decision = planner.decision();
  RCLCPP_INFO(node_->get_logger(),
      "XYTHETA_SELECTION candidates=%zu round_trips=%d filtered_by_return_check_count=%d "
      "timeouts=%d target=%d reason=%s elapsed_us=%d strategy=%s kind=%s cluster=%d "
      "anchor_xyyaw=%.4f,%.4f,%.4f target_xy=%.4f,%.4f",
      candidates.size(), planner.metrics().round_trip_feasible_count,
      planner.metrics().filtered_by_return_check_count, planner.metrics().search_timeout_count,
      decision.selected_candidate_id, planner.reason().c_str(), find_path_runtime_,
      ht_cost_ns::explorationStrategyModeName(planner.scoring.strategy),
      selected ? ht_cost_ns::decisionCandidateKindName(decision.selected_kind) : "NONE",
      decision.selected_cluster_id, robot.x, robot.y, robot.yaw,
      decision.selected_target_position.x, decision.selected_target_position.y);
  ExplorationPath route;
  if (!selected) return route;
  // Synthetic Tier-2 IDs are not rolling-grid indices.
  for (const auto& c : candidates) {
    if (c.viewpoint_id == decision.selected_candidate_id) {
      last_selected_viewpoint_indices_.push_back(c.viewpoint_id);
      viewpoint_manager_->SetViewPointSelected(c.viewpoint_id, true);
    }
  }
  const auto& path = decision.selected_outbound_trajectory;
  for (size_t i = 0; i < path.size(); ++i) {
    Node n(Eigen::Vector3d(path[i].x, path[i].y, robot_position_.z()));
    n.type_ = i == 0 ? NodeType::ROBOT :
        (i + 1 == path.size() ? NodeType::LOCAL_VIEWPOINT : NodeType::LOCAL_VIA_POINT);
    if (n.type_ == NodeType::LOCAL_VIEWPOINT && !last_selected_viewpoint_indices_.empty())
      n.local_viewpoint_ind_ = decision.selected_candidate_id;
    route.Append(n);
  }
  return route;
}

bool LocalCoveragePlanner::GetXYThetaTarget(Eigen::Vector3d& target) const {
  if (!xytheta_exploration_ || !xytheta_exploration_->decision().has_target) return false;
  const auto& goal = xytheta_exploration_->decision().selected_target_position;
  target = Eigen::Vector3d(goal.x, goal.y, goal.z);
  return target.allFinite();
}

std::string LocalCoveragePlanner::XYThetaReason() const {
  return xytheta_exploration_ ? xytheta_exploration_->reason() : "XYTHETA_WAIT_PLAN";
}

bool LocalCoveragePlanner::VerifyXYThetaPath(ht_cost_ns::Pose2 current) {
  if (!xytheta_exploration_) return false;
  auto ht = viewpoint_manager_->HT();
  ht->beginCycle();
  const auto latest = ht->explorationSnapshot();
  auto& planner = *xytheta_exploration_;
  if (!planner.verify(latest.get(), current, ht->lookahead(), node_->now().seconds(),
          [this](auto p, double v) { return XYThetaCollision(p, v); }, ht_execution_failures_,
          [&](auto a, auto b) { return ht->permits(ht->motionSupport(a, b)); })) {
    ClearHTPath();
    return false;
  }
  if (!ht->explorationSnapshotCurrent()) {
    ClearHTPath();
    return planner.hold("XYTHETA_MAP_CHANGED_DURING_CHECK");
  }
  if (!ht_output_path_.poses.empty()) return true;  // heartbeat, keep the issue stamp
  ht_output_path_.header.frame_id = "map";
  ht_output_path_.header.stamp = node_->now();
  for (const auto& p : planner.prefix()) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = ht_output_path_.header;
    pose.pose.position.x = p.x;
    pose.pose.position.y = p.y;
    pose.pose.position.z = robot_position_.z();
    pose.pose.orientation.z = std::sin(p.yaw / 2);
    pose.pose.orientation.w = std::cos(p.yaw / 2);
    ht_output_path_.poses.push_back(pose);
  }
  return true;
}

void LocalCoveragePlanner::PublishHTPath() {
  if (!viewpoint_manager_->HT()->enabled()) return;
  ht_output_path_.header.frame_id="map";
  ht_output_path_.header.stamp=node_->now();
  ht_path_pub_->publish(ht_output_path_);
}

void LocalCoveragePlanner::GetSelectedViewPointVisCloud(
    pcl::PointCloud<pcl::PointXYZI>::Ptr &cloud) {
  cloud->clear();
  for (const auto &viewpoint_index : last_selected_viewpoint_indices_) {
    geometry_msgs::msg::Point position =
        viewpoint_manager_->GetViewPointPosition(viewpoint_index);
    pcl::PointXYZI point;
    point.x = position.x;
    point.y = position.y;
    point.z = position.z;
    if (viewpoint_index == robot_viewpoint_ind_) {
      point.intensity = 0.0;
    } else if (viewpoint_index == start_viewpoint_ind_) {
      point.intensity = 1.0;
    } else if (viewpoint_index == end_viewpoint_ind_) {
      point.intensity = 2.0;
    } else {
      point.intensity = 3.0;
    }
    cloud->points.push_back(point);
  }
}

} // namespace local_coverage_planner_ns

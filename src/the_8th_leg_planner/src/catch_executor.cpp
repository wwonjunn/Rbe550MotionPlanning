#include <map>
#include <random>
#include <thread>
#include <cmath>
#include <limits>
#include <algorithm>
#include <chrono>
#include <fstream>
#include <cstdlib>

#include <rclcpp/rclcpp.hpp>
#include <moveit/planning_interface/planning_interface.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit/planning_scene_monitor/planning_scene_monitor.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

// execution (time-parameterize + send through MoveIt)
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>


// catch stuff
#include <mutex>
#include <condition_variable>
#include <optional>
#include <sensor_msgs/msg/joint_state.hpp>

using Config = std::vector<double>;   // 6 joint angles

struct TreeNode {
  Config q;            // joint configuration
  int parent;          // index of parent in tree, -1 for root
  double cost;         // path cost from root
  Eigen::Vector3d ee;  // end-effector position (cached FK, for drawing)
};

struct RunResult {
  bool success;
  int iters;
  size_t treeSize;
  double cost;
  size_t waypoints;
  double ms;
  double firstMs;
  double firstCost;
  size_t goalCount;
};

Config sample(std::mt19937& rng, const std::vector<std::pair<double, double>>& bounds, const Config& goal, double goal_bias) {
  // Returns 6 position config position (pose) within bounds
  // & on rng doesn't make copy of orgininal and repeat same rng
  // goal_bias <% of picking towards goal in decimal>
  Config randomConfig{};
  std::uniform_real_distribution<double> distbias(0.0, 1.0);
  double bias = distbias(rng); // generate rng to determine action 1. Random Config 2. Rrturn Goal
  if (bias < goal_bias) {
    return goal;
  } else {
    for (const auto& [min, max] : bounds) {
      std::uniform_real_distribution<double>dist(min,max);
      randomConfig.push_back(dist(rng));
    }
  }
  return randomConfig;
}

double getDist(const Config& pointA, const Config& pointB){
  // Simple euclidian distance of motion poses
  double dist {0};
  for (size_t i{0}; i<pointA.size(); i++){
    double d = pointA[i] - pointB[i];
    dist += d * d;
  }
  dist = std::sqrt(dist);
  return dist;
}

int nearest(const Config& pose, const std::vector<TreeNode>& ntree){
  // returns idx of the nearest TreeNode from a pose
  int smallestIdx{0};
  double smallestDist{std::numeric_limits<double>::infinity()};
  double dist{};

  for (size_t i{0}; i<ntree.size(); i++) {
    dist = getDist(pose, ntree[i].q);
    if (dist < smallestDist) {
      smallestDist = dist;
      smallestIdx = static_cast<int>(i);
    }
  }
  return smallestIdx;
}

Config steer(const Config& nearPose, const Config& randomPose, const double step){
  // returns the pose to be added to tree
  // step is how far from nearest in rad
  double dist {getDist(nearPose, randomPose)};
  if (dist <= step) {
    return randomPose;
  }

  Config newPose {nearPose};
  for (size_t i{0}; i<nearPose.size(); i++) {
    newPose[i] += ((randomPose[i]-nearPose[i]) * (step/dist)); // proportionate math: might consider an actual distance traveled math later
  }
  return newPose;
}

std::vector<Config> extractPath(const std::vector<TreeNode>& tree, int goalIdx) {
  // shows the full path if path is found from Root -> Goal
  std::vector<Config> fullPath {};
  int tracker {goalIdx};

  while (tracker != -1) {
    fullPath.push_back(tree[tracker].q);
    tracker = tree[tracker].parent;
  }
  std::reverse(fullPath.begin(), fullPath.end());
  return fullPath;

}

std::vector<int> nearbyNodes (const Config& newNode, const std::vector<TreeNode>& tree, const double radius) {
  // returns vector<in> in index of nearby nodes from newNode
  std::vector<int> nearList {};

  for(size_t i {0}; i < tree.size(); i++) {
    if (getDist(newNode, tree[i].q) <= radius) {
      nearList.push_back(static_cast<int>(i));
    }
  }
  return nearList;
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv); // reading launch args
  // create node for param, makes sure it takes input params
  auto node = std::make_shared<rclcpp::Node>("catch_executor",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  auto directTrajPub = node->create_publisher<trajectory_msgs::msg::JointTrajectory>(
    "arm_controller/joint_trajectory", 10);


  // Spin in the background so MoveIt's monitors can receive messages
  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  std::thread spinner([&exec]() { exec.spin(); });
  // params (config/catch_executor.yaml)
  const double catchBudgetMs {node->get_parameter_or("catch_budget_ms", 100.0)}; // rrt* time when racing the ball
  const double returnBudgetMs {node->get_parameter_or("return_budget_ms", 300.0)}; // rrt* time going back, no rush
  const double catchScale {node->get_parameter_or("catch_scale", 1.0)}; // fraction of joint_limits.yaml speed
  const double returnScale {node->get_parameter_or("return_scale", 0.5)};
  const double returnDelay {node->get_parameter_or("return_delay", 0.5)}; // s to wait after the catch before going back
  const bool useBox {node->get_parameter_or("use_box", false)}; // box isnt in gazebo, off for catching
  const std::string restPose {node->get_parameter_or<std::string>("rest_pose", "home")};
  const bool firstSolution {node->get_parameter_or("first_solution", true)}; // catch: stop rrt* at the first path
  const bool useShortcut {node->get_parameter_or("use_shortcut", true)}; // clean the path up before timing it

  // --- MoveIt planning scene: robot model, current state, the box ---
  auto psm = std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(node, "robot_description");
  psm->startSceneMonitor();
  psm->startStateMonitor();
  bool sceneOk = psm->requestPlanningSceneState();
  RCLCPP_DEBUG(node->get_logger(), "scene request ok? %d", sceneOk);
  psm->getStateMonitor()->waitForCompleteState("arm", 5.0);

  // Freeze a private copy of the scene for this planning run
  planning_scene::PlanningScenePtr scene;
  {
    planning_scene_monitor::LockedPlanningSceneRO locked(psm);
    scene = planning_scene::PlanningScene::clone(locked);
  }

  if (useBox) {
    // two short pillars beside the arm, turning toward side throws has to go over them
    moveit::planning_interface::PlanningSceneInterface psi;
    scene->removeAllCollisionObjects();
    psi.removeCollisionObjects({"box1"});
    for (int side : {1, -1}) {
      moveit_msgs::msg::CollisionObject rod;
      rod.header.frame_id = "world";
      rod.id = (side > 0) ? "rod_a" : "rod_b";
      shape_msgs::msg::SolidPrimitive prim;
      prim.type = shape_msgs::msg::SolidPrimitive::BOX;
      const double pad {node->get_parameter_or("rod_padding", 0.02)}; // planner keeps this much clearance
      prim.dimensions = {0.086 + 2 * pad, 0.086 + 2 * pad, 0.795 + 2 * pad};
      geometry_msgs::msg::Pose pose;
      pose.position.x = side * 0.048; // 0.12 m from the axis, at 66 and 246 deg
      pose.position.y = side * 0.111;
      pose.position.z = 0.9025;
      pose.orientation.w = 1.0;
      rod.primitives.push_back(prim);
      rod.primitive_poses.push_back(pose);
      rod.operation = moveit_msgs::msg::CollisionObject::ADD;
      scene->processCollisionObjectMsg(rod); // rrt* checks against this
      psi.applyCollisionObject(rod); // move_group too, so IK and rviz see it
    }
  }

  const auto* jmg = scene->getRobotModel()->getJointModelGroup("arm"); // const so read only
  moveit::core::RobotState state = scene->getCurrentState();

  // Joint bounds from yURDF limits for the planner to select within limits
  std::vector<std::pair<double, double>> bounds;
  for (const auto* jm : jmg->getActiveJointModels()) { // skip world joint
    const auto& b = jm->getVariableBounds()[0]; // [0] for angle
    bounds.emplace_back(b.min_position_, b.max_position_);
  }

  // Start = home hard coded in SRDF (not current state, so benchmarks are repeatable). Goal = goal_a hard coded in SRDF
  std::map<std::string, double> start_map;
  jmg->getVariableDefaultPositions("home", start_map);
  Config start;
  for (const auto& name : jmg->getActiveJointModelNames()) start.push_back(start_map[name]);
  std::map<std::string, double> goal_map;
  jmg->getVariableDefaultPositions("goal_a", goal_map);
  Config goal;
  for (const auto& name : jmg->getActiveJointModelNames()) goal.push_back(goal_map[name]);

  // Collision check: box, self-collision, SRDF disabled pairs
  auto isValid = [&](const Config& q) {
    state.setJointGroupPositions(jmg, q);
    state.update(); // recalc
    return scene->isStateValid(state, "arm");
  };

  // Forward kinematics: joint angles -> end-effector position
  auto fk = [&](const Config& q) {
    state.setJointGroupPositions(jmg, q);
    state.update();
    return Eigen::Vector3d(state.getGlobalLinkTransform("link_7").translation());
  };

    // Debug helper: turn a Config into a printable string
  auto str = [](const Config& q) {
    std::string s = "[";
    for (double v : q) s += std::to_string(v) + " ";
    return s + "]";
  };

  // Sanity check comments
  RCLCPP_DEBUG(node->get_logger(), "start = %s", str(start).c_str());
  RCLCPP_DEBUG(node->get_logger(), "goal  = %s", str(goal).c_str());
  for (size_t i = 0; i < bounds.size(); ++i)
  RCLCPP_DEBUG(node->get_logger(), "joint %zu bounds: [%f, %f]", i, bounds[i].first, bounds[i].second);
  RCLCPP_DEBUG(node->get_logger(), "start valid? %d   goal valid? %d", isValid(start), isValid(goal));
  RCLCPP_INFO(node->get_logger(), "obstacles in scene: %zu", scene->getWorld()->size());
  // Fixed seed -> identical runs for now
  std::mt19937 rng(42);

  // Tree visualization
  auto marker_pub = node->create_publisher<visualization_msgs::msg::Marker>("rrt_tree", 10);
  std::vector<TreeNode> tree;
  auto publishTree = [&]() {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = "world";
    m.header.stamp = node->now();
    m.ns = "rrt_tree";
    m.id = 0;
    m.type = visualization_msgs::msg::Marker::LINE_LIST;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.orientation.w = 1.0;
    m.scale.x = 0.002;
    m.color.g = 1.0;
    m.color.a = 0.8;
    for (size_t i = 1; i < tree.size(); ++i) {
      const auto& a = tree[i].ee;
      const auto& b = tree[tree[i].parent].ee;
      geometry_msgs::msg::Point pa, pb;
      pa.x = a.x(); pa.y = a.y(); pa.z = a.z();
      pb.x = b.x(); pb.y = b.y(); pb.z = b.z();
      m.points.push_back(pa);
      m.points.push_back(pb);
    }
    marker_pub->publish(m);
  };

  tree.push_back({start, -1, 0.0, fk(start)});
  RCLCPP_DEBUG(node->get_logger(), "Start and goal loaded. Planning...");

  // RRT LOGIC ======================================
  // Functions that need Moveit
  auto edgeValid = [&](const Config& newNode, const Config& nearNode, double checkRes) -> bool {
    // Checks evenly spaced points from nearNode to newNode for collisions.
    // nearNode is already in the tree (already valid), so start at k = 1.
    double dist {getDist(newNode, nearNode)};
    int n {static_cast<int>(std::ceil(dist / checkRes))};

    Config point(nearNode.size());
    for (int k {1}; k <= n; k++) {
      double t {static_cast<double>(k) / n}; // fraction of the way along the edge
      for (size_t i {0}; i < nearNode.size(); i++) {
        point[i] = nearNode[i] + t * (newNode[i] - nearNode[i]);
      }
      if (!isValid(point)) return false;
    }
    return true; // every check passed
  };

  auto bestParent = [&](const Config& newNode, const std::vector<int>& neighbors,
                        const std::vector<TreeNode>& ntree, const int idx, const double checkRes) -> int {
    // return cloest parent index for nearNode Optimization based on cost
    double minCost {ntree[idx].cost + getDist(newNode, ntree[idx].q)};
    int minCostIdx {idx};

    for(size_t i {0}; i < neighbors.size(); i++) {
    // find which of is smallest cost
    int n {neighbors[i]};
    if (ntree[n].cost + getDist(newNode, ntree[n].q) < minCost) {
      if (edgeValid(newNode, ntree[n].q, checkRes))
        {
        minCost = ntree[n].cost + getDist(newNode, ntree[n].q);
        minCostIdx = n;
        }
    }
    }
    return minCostIdx;
  };

  auto rewire = [&](const Config& newNode, std::vector<TreeNode>& tree, const std::vector<int>& neighbors, const double checkRes)-> void {
    // rewire surrounding nodes for better optimization
    double potentialCost {};
    int newIdx {static_cast<int>(tree.size()) - 1}; //idx of new Node

    for(size_t i {0}; i < neighbors.size(); i++) {
      int n {neighbors[i]};
      potentialCost = tree[newIdx].cost + getDist(newNode, tree[n].q);
      if (potentialCost < tree[n].cost && edgeValid(newNode, tree[n].q, checkRes)) {
        tree[n].parent = newIdx; // new parent is new Node
        tree[n].cost = potentialCost;
      }
    }
    return;
  };
  // Constants (mostly tunable)
  const double stepSize {0.5}; // furthest dist (rad) it'll plot next pose
  const double goalBias {0.05}; // use goal pose how often
  const double checkRes {.02}; // fine checking between node. clean number
  const double golTol {0.05}; // how close to goal before counting as solved
  const int maxIter {50000}; // Safety check for Timer error
  const double radius {1.50}; // 1.5x stepsize
  double timeBudgetMs {2000.0}; // max time for RRT*
  bool stopAtFirst {false};

  // Only once for RVIZ
  std::vector<Config> bestPath {};
  const bool executePath {true}; // true: plan one seed for robot : false: 10-seed benchmark
  const unsigned execSeed {1};    // which seed to execute
  // BENCHMARK
  auto runRRT = [&](unsigned seed) -> RunResult {
    rng.seed(seed); // different seed each run
    tree.clear(); // fresh tree each run
    tree.push_back({start, -1, 0.0, fk(start)}); // root
    int itersUsed {maxIter};
    size_t waypointsUsed {0};
    auto t0 = std::chrono::steady_clock::now(); // timer start

    // Core Logic
    Config randNode {};
    Config newNode {};
    int idx {};
    bool reached {false};
    std::vector<int> neighbors {};
    int closestNeighbor {};
    std::vector<int> goalNodes {}; // goal idx
    std::vector<double> goalTimes {}; // goal times
    std::vector<double> goalCosts {}; // goal costs
    int iter {0};

    for (; iter<maxIter; iter++){
      double elapsedMs {std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count()};
      if (elapsedMs >= timeBudgetMs) {break;}

      randNode = sample(rng, bounds, goal, goalBias); // random pose gen
      idx = nearest(randNode, tree); // nearest node find
      newNode = steer(tree[idx].q, randNode, stepSize); // random pose -> pose to add
      if (getDist(newNode, tree[idx].q) < 1e-3) {continue;} // goal duplicate fix

      if (!edgeValid(newNode, tree[idx].q, checkRes)){continue;}
      else { // find closest, put that in, rewire neighbors
        neighbors = nearbyNodes(newNode, tree, radius);
        closestNeighbor = bestParent(newNode, neighbors, tree, idx, checkRes);
        tree.push_back({newNode, closestNeighbor, tree[closestNeighbor].cost + getDist(newNode, tree[closestNeighbor].q), fk(newNode)});
        rewire(newNode, tree, neighbors, checkRes);
      }
      if (getDist(goal, newNode) <= golTol) {
        // GOAL FOUND. bookmark
        goalNodes.push_back(static_cast<int>(tree.size()) - 1);
        goalTimes.push_back(elapsedMs);
        goalCosts.push_back(tree.back().cost);
        reached = true;
        if (stopAtFirst) {break;}
      }
    }

    auto t1 = std::chrono::steady_clock::now();
    double ms {std::chrono::duration<double, std::milli>(t1 - t0).count()};
    itersUsed = iter;
    double bestCost {};
    double firstMs {};
    double firstCost {};
    if (!reached) {
      RCLCPP_DEBUG(node->get_logger(), "No path found within time budget");
    } else {
      std::vector<Config> goalPath {};
      firstMs = goalTimes[0];
      firstCost = goalCosts[0];
      bestCost = std::numeric_limits<double>::infinity();

      // find cheapest goal path
      for (int g : goalNodes) {
        std::vector<Config> path {extractPath(tree, g)};
        double c {};
        for (size_t k {1}; k < path.size(); k++) {
          c += getDist(path[k - 1], path[k]);
        }
        if (c < bestCost) {
          bestCost = c;
          goalPath = path;
        }
      }

      // snap path end onto exact goal
      double gap {getDist(goalPath.back(), goal)};
      if (gap > 1e-6) {
        if (edgeValid(goal, goalPath.back(), checkRes)) { // make sure
          goalPath.push_back(goal);
          bestCost += gap;
        } else {
          RCLCPP_WARN(node->get_logger(), "edgeValid failed for Goal snap (gap %.3f rad)", gap);
        }
      }
      // print to compare first goal found with best
      RCLCPP_DEBUG(node->get_logger(), "First goal time & cost: %.3f %.3f",
                  goalTimes[0] , goalCosts[0]);
      RCLCPP_DEBUG(node->get_logger(), "Best path cost: %.3f rad (%zu goal nodes)",
                  bestCost, goalNodes.size());

      waypointsUsed = goalPath.size();
      RCLCPP_DEBUG(node->get_logger(), "path has %zu waypoints", goalPath.size());
      RCLCPP_DEBUG(node->get_logger(), "first = %s", str(goalPath.front()).c_str());
      RCLCPP_DEBUG(node->get_logger(), "last  = %s", str(goalPath.back()).c_str());

      bestPath = goalPath;
    }
    return {reached, itersUsed, tree.size(), bestCost, waypointsUsed, ms,
            firstMs, firstCost, goalNodes.size()};
  };

  // shortcut, take 2 random waypoints, if the straight line between them is clear, drop everything in between
  auto shortcut = [&](std::vector<Config>& path, int tries) {
    for (int t {0}; t < tries; t++) {
      if (path.size() < 3) {break;} // just start + goal left
      std::uniform_int_distribution<size_t> pick(0, path.size() - 1);
      size_t a {pick(rng)};
      size_t b {pick(rng)};
      if (a > b) {std::swap(a, b);}
      if (b - a < 2) {continue;} // neighbors, nothing in between to drop
      if (edgeValid(path[b], path[a], checkRes)) {
        path.erase(path.begin() + a + 1, path.begin() + b);
      }
    }
  };
  // CATCH LOOP
  // /intercept/joint_goal comes in on the spin thread, gets parked in `pending`,
  // main thread picks it up, plans, executes, goes back to rest, repeat

  moveit::planning_interface::MoveGroupInterface mgi(node, "arm"); // make once

  struct CatchGoal {
    Config q; // 6 joint angles in jmg order
    rclcpp::Time deadline; // when the ball gets there
  };
  std::mutex mtx; // guards pending + busy
  std::condition_variable cv; // wakes the main thread when a goal shows up
  std::optional<CatchGoal> pending;
  bool busy {false};
  const std::vector<std::string> armJoints {jmg->getActiveJointModelNames()};

  auto sub = node->create_subscription<sensor_msgs::msg::JointState>("/intercept/joint_goal", 10,
    [&](sensor_msgs::msg::JointState::SharedPtr msg) {
      // runs on the spin thread so keep it quick, just park the goal
      std::map<std::string, double> byName; // match by name, order isnt guaranteed
      for (size_t i {0}; i < msg->name.size(); i++) {
        byName[msg->name[i]] = msg->position[i];
      }
      Config q;
      for (const auto& n : armJoints) {
        if (byName.count(n) == 0) {
          RCLCPP_WARN(node->get_logger(), "joint goal missing %s, ignoring", n.c_str());
          return;
        }
        q.push_back(byName[n]);
      }
      std::lock_guard<std::mutex> lock(mtx);
      if (busy) {
        RCLCPP_WARN(node->get_logger(), "still busy with the last throw, skipping this one");
        return;
      }
      pending = CatchGoal{q, rclcpp::Time(msg->header.stamp)};
      cv.notify_one();
    });

  // waypoints
  auto makeTraj = [&](const std::vector<Config>& path, double scale,
                      moveit_msgs::msg::RobotTrajectory& out, double& duration) -> bool {
    robot_trajectory::RobotTrajectory traj(scene->getRobotModel(), jmg);
    moveit::core::RobotState wp(state);
    for (const Config& q : path) {
      wp.setJointGroupPositions(jmg, q);
      wp.update();
      traj.addSuffixWayPoint(wp, 0.0);
    }
    trajectory_processing::TimeOptimalTrajectoryGeneration totg(0.01, 0.05);
    if (!totg.computeTimeStamps(traj, scale, scale)) return false;
    traj.getRobotTrajectoryMsg(out);
    duration = traj.getDuration();
    return true;
  };

  // plan from wherever the arm is right now to target with a time budget
  unsigned seedCount {1};
  size_t rawWaypoints {0}; // before shortcut, for the log
  auto planFromHere = [&](const Config& target, double budgetMs, bool firstOnly = false) -> bool {
    psm->getStateMonitor()->getCurrentState()->copyJointGroupPositions(jmg, start);
    goal = target;
    timeBudgetMs = budgetMs;
    stopAtFirst = firstOnly;
    RunResult r {runRRT(seedCount++)};
    if (!r.success || bestPath.empty()) return false;
    rawWaypoints = bestPath.size();
    if (useShortcut) shortcut(bestPath, 30); // cap number
    return true;
  };

  std::map<std::string, double> rest_map;
  if (!jmg->getVariableDefaultPositions(restPose, rest_map)) {
    RCLCPP_ERROR(node->get_logger(), "no group_state '%s' in the SRDF, check rest_pose", restPose.c_str());
    rclcpp::shutdown();
    spinner.join();
    return 1;
  }
  Config rest;
  for (const auto& name : jmg->getActiveJointModelNames()) rest.push_back(rest_map[name]);

  // start at rest, not home
  {
    moveit_msgs::msg::RobotTrajectory startTraj;
    double startS {0.0};
    if (planFromHere(rest, returnBudgetMs) && makeTraj(bestPath, returnScale, startTraj, startS)) {
      mgi.execute(startTraj);
    } else {
      RCLCPP_WARN(node->get_logger(), "couldnt get to %s at startup", restPose.c_str());
    }
  }
  RCLCPP_INFO(node->get_logger(), "catch executor ready (catch budget %.0f ms, speed %.0f%%), waiting for /intercept/joint_goal",
              catchBudgetMs, catchScale * 100.0);

  for (const auto &id : scene->getWorld()->getObjectIds()) {
    RCLCPP_INFO(node->get_logger(), "  world object: '%s'", id.c_str());
  }
  RCLCPP_INFO(node->get_logger(), "home valid: %d", isValid(rest));
  RCLCPP_INFO(node->get_logger(), "rest (%s) values: %s | valid: %d",
            restPose.c_str(), str(rest).c_str(), isValid(rest));


  while (rclcpp::ok()) {
    CatchGoal g;
    {
      std::unique_lock<std::mutex> lock(mtx);
      cv.wait_for(lock, std::chrono::milliseconds(200), [&] { return pending.has_value(); });
      if (!pending) continue; // timed out
      g = *pending;
      pending.reset();
      busy = true;
    }

    double leadMs {(g.deadline - node->now()).seconds() * 1000.0};
    RCLCPP_DEBUG(node->get_logger(), "---- new catch, %.0f ms until the ball gets there", leadMs);

    auto tPlan = std::chrono::steady_clock::now();
    bool planned {planFromHere(g.q, catchBudgetMs, firstSolution)};
    double planMs {std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tPlan).count()};

    moveit_msgs::msg::RobotTrajectory trajMsg;
    double motionS {0.0};
    if (!planned) {
      RCLCPP_WARN(node->get_logger(), "no path in %.0f ms, skipping this throw", planMs);
    } else if (!makeTraj(bestPath, catchScale, trajMsg, motionS)) {
      RCLCPP_WARN(node->get_logger(), "time parameterization failed, skipping this throw");
    } else {
      // positive slack = early (fine), negative = late (miss)
      double leftMs {(g.deadline - node->now()).seconds() * 1000.0};
      RCLCPP_INFO(node->get_logger(), "lead %.0f ms | planned in %.0f ms, %zu -> %zu waypoints | motion %.0f ms -> expect %s by %.0f ms",
                  leadMs, planMs, rawWaypoints, bestPath.size(), motionS * 1000.0,
                  (leftMs >= motionS * 1000.0) ? "EARLY" : "LATE", std::abs(leftMs - motionS * 1000.0));

      bool done {mgi.execute(trajMsg) == moveit::core::MoveItErrorCode::SUCCESS};

      // how it actually went
      double arriveMs {(g.deadline - node->now()).seconds() * 1000.0};
      Config liveQ;
      psm->getStateMonitor()->getCurrentState()->copyJointGroupPositions(jmg, liveQ);
      RCLCPP_INFO(node->get_logger(), "execution %s, arrived %.0f ms %s, joint error %.3f rad",
                  done ? "SUCCEEDED" : "FAILED", std::abs(arriveMs), (arriveMs >= 0.0) ? "EARLY" : "LATE",
                  getDist(liveQ, g.q));
      publishTree();
    }

    // wait for the ball, then return_delay more
    double holdS {(g.deadline - node->now()).seconds() + returnDelay};
    if (holdS > 0.0) {
      rclcpp::sleep_for(std::chrono::milliseconds(static_cast<int>(holdS * 1000.0)));
    }

    if (planFromHere(rest, returnBudgetMs) && makeTraj(bestPath, returnScale, trajMsg, motionS)) {
      RCLCPP_INFO(node->get_logger(), "RETURNING to rest pose: %zu waypoints, duration %.2f s, start=%s -> end=%s",
                  trajMsg.joint_trajectory.points.size(), motionS,
                  str(trajMsg.joint_trajectory.points.front().positions).c_str(),
                  str(trajMsg.joint_trajectory.points.back().positions).c_str());
      auto res = mgi.execute(trajMsg);
      Config afterQ;
      psm->getStateMonitor()->getCurrentState()->copyJointGroupPositions(jmg, afterQ);
      RCLCPP_INFO(node->get_logger(), "AFTER return (code %d): %s", res.val, str(afterQ).c_str());

      if (res != moveit::core::MoveItErrorCode::SUCCESS) {
        Config stuckQ;
        psm->getStateMonitor()->getCurrentState()->copyJointGroupPositions(jmg, stuckQ);
        RCLCPP_ERROR(node->get_logger(), "Return execute() failed (code %d) at %s",
                     res.val, str(stuckQ).c_str());}
    } else {
      RCLCPP_WARN(node->get_logger(), "couldnt plan back to %s", restPose.c_str());
    }

    {
      std::lock_guard<std::mutex> lock(mtx);
      busy = false;
    }
  }

  rclcpp::shutdown();
  spinner.join();
  return 0;
}
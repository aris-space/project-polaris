// Nav2 WaypointTaskExecutor plugin: per-waypoint actions of the active mission.
//
// The mission comes from autonomy_bringup_pkg/mission_manager on /mission/active
// (custom_msgs/Mission, latched). At each waypoint the Nav2 goal pose is matched to the
// mission waypoints by map XY position (within match_tolerance_m) -- NOT by the follower's list
// index alone, which is 0 for every single-pose goal (go_to_waypoint --index N). If several
// waypoints are that close (e.g. a loop ending at its start), the one whose list index equals
// the follower index wins, so a full mission run always gets its own waypoint.
// Then, by the waypoint's action:
//   PASS    -> plain pause (plain_waypoint_pause_ms), as Nav2's WaitAtWaypoint did.
//   WAIT    -> hold hold_s without publishing cmd_vel: the mavlink bridge's cmd_vel watchdog
//              then station-holds XY (DVL) + depth (pressure).
//   SURFACE -> rise to the ice ceiling / water surface, hold contact for hold_s, descend back
//              to the arrival depth (rise capped at rise_cap_m).
// No mission, or no waypoint near the goal (e.g. the datum moved mid-run) -> plain pause.
//
// Progress: every phase (PAUSE, WAIT, RISE, HOLD, REAPPROACH, DESCEND, DONE / FAILED) is published
// as custom_msgs/WaypointTaskState on task_state_topic (on change and at 2 Hz); mission_control
// turns it into the operator's progress line.
// Stop: a message on abort_topic (std_msgs/Empty, sent by mission_control on Stop / Abort) ends
// the current task at once: zero velocity, no further rise / hold / descend, return false. The
// vehicle stays where it is (the bridge holds it in GUIDED). An abort up to abort_window_s before
// a task starts also stops that task (the Nav2 cancel may arrive just after the next arrival).
//
// processAtWaypoint() runs synchronously on nav2_waypoint_follower's own
// dedicated callback_group_executor_ thread (same mechanism that already
// lets the stock "wait_at_waypoint" plugin block with rclcpp::sleep_for
// without freezing the rest of Nav2). Our own subscriptions below are left
// on the node's default callback group, which keeps being serviced by the
// node's main spin() loop on a different thread the whole time we block
// here -- no extra executor/thread needed.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "custom_msgs/msg/mission.hpp"
#include "custom_msgs/msg/waypoint_task_state.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_core/waypoint_task_executor.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "orca_nav2/param_macro.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/string.hpp"

namespace orca_nav2
{

class IceApproachTaskExecutor : public nav2_core::WaypointTaskExecutor
{
public:
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & weak_parent,
    const std::string & plugin_name) override
  {
    auto node = weak_parent.lock();
    logger_ = node->get_logger();
    clock_ = node->get_clock();

    PARAMETER(node, plugin_name, rise_vel, 0.05)
    PARAMETER(node, plugin_name, press_vel, 0.03)
    // true: HOLD sends a zero Twist instead of pressing up with press_vel (open-water test at the
    // surface; zero velocities in GUIDED as a stand-in for position hold).
    PARAMETER(node, plugin_name, hold_zero_vel, false)
    PARAMETER(node, plugin_name, descend_vel, 0.05)
    PARAMETER(node, plugin_name, crawl_dist_m, 0.15)
    PARAMETER(node, plugin_name, crawl_vel, 0.02)
    PARAMETER(node, plugin_name, depth_tolerance_m, 0.10)
    PARAMETER(node, plugin_name, rise_timeout_s, 60.0)
    PARAMETER(node, plugin_name, descend_timeout_s, 60.0)
    PARAMETER(node, plugin_name, contact_lost_grace_s, 2.0)
    PARAMETER(node, plugin_name, plain_waypoint_pause_ms, 1250.0)
    PARAMETER(node, plugin_name, cmd_rate_hz, 10.0)
    PARAMETER(node, plugin_name, touching_topic, std::string("/ice_touch_detection/touching"))
    PARAMETER(node, plugin_name, ultrasonic_topic, std::string("/top/ultrasonic/distance"))
    PARAMETER(node, plugin_name, odom_topic, std::string("/odometry/filtered/local"))
    PARAMETER(node, plugin_name, mode_topic, std::string("/mode_control/current_mode"))
    PARAMETER(node, plugin_name, mission_topic, std::string("/mission/active"))
    // Max XY distance [m] between the Nav2 goal and a mission waypoint to count as that waypoint.
    PARAMETER(node, plugin_name, match_tolerance_m, 0.3)
    PARAMETER(node, plugin_name, cmd_vel_topic, std::string("/pixhawk/cmd_vel"))
    PARAMETER(node, plugin_name, task_state_topic, std::string("/mission/task_state"))
    PARAMETER(node, plugin_name, abort_topic, std::string("/mission/abort_task"))
    PARAMETER(node, plugin_name, abort_window_s, 5.0)

    touching_sub_ = node->create_subscription<std_msgs::msg::Bool>(
      touching_topic_, rclcpp::QoS(10),
      [this](std_msgs::msg::Bool::ConstSharedPtr msg) {touching_.store(msg->data);});

    ultrasonic_sub_ = node->create_subscription<std_msgs::msg::Float32>(
      ultrasonic_topic_, rclcpp::QoS(10),
      [this](std_msgs::msg::Float32::ConstSharedPtr msg) {ultrasonic_m_.store(msg->data);});

    odom_sub_ = node->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::QoS(10),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        current_z_.store(msg->pose.pose.position.z);
      });

    mode_sub_ = node->create_subscription<std_msgs::msg::String>(
      mode_topic_, rclcpp::QoS(10),
      [this](std_msgs::msg::String::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lk(mode_mutex_);
        current_mode_ = msg->data;
      });

    // TRANSIENT_LOCAL to match mission_manager's latched publisher -- a QoS mismatch here
    // would silently drop the mission.
    rclcpp::QoS mission_qos(1);
    mission_qos.transient_local().reliable();
    mission_sub_ = node->create_subscription<custom_msgs::msg::Mission>(
      mission_topic_, mission_qos,
      std::bind(&IceApproachTaskExecutor::onMission, this, std::placeholders::_1));

    cmd_vel_pub_ = node->create_publisher<geometry_msgs::msg::Twist>(
      cmd_vel_topic_, rclcpp::QoS(1).reliable());

    task_state_pub_ = node->create_publisher<custom_msgs::msg::WaypointTaskState>(
      task_state_topic_, rclcpp::QoS(10).reliable());
    abort_sub_ = node->create_subscription<std_msgs::msg::Empty>(
      abort_topic_, rclcpp::QoS(10).reliable(),
      [this](std_msgs::msg::Empty::ConstSharedPtr) {
        abort_ns_.store(steadyNs());
        RCLCPP_WARN(logger_, "Abort received on %s: ending the waypoint task", abort_topic_.c_str());
      });

    RCLCPP_INFO(logger_, "IceApproachTaskExecutor configured");
  }

  bool processAtWaypoint(
    const geometry_msgs::msg::PoseStamped & curr_pose, const int & curr_waypoint_index) override
  {
    task_start_ns_ = steadyNs();
    WaypointAction wp;
    const bool matched = matchWaypoint(curr_pose, curr_waypoint_index, wp);
    beginTask(matched ? wp.index : -1, curr_waypoint_index);
    if (aborted()) {
      return endTask(false, "aborted before the task started");
    }
    if (!matched || (wp.action != custom_msgs::msg::MissionWaypoint::ACTION_WAIT &&
      wp.action != custom_msgs::msg::MissionWaypoint::ACTION_SURFACE))
    {
      const bool ok = plainPause();
      return endTask(ok, ok ? "" : "aborted");
    }
    if (wp.action == custom_msgs::msg::MissionWaypoint::ACTION_WAIT) {
      const bool ok = holdPosition(wp.hold_s, curr_waypoint_index);
      return endTask(ok, ok ? "" : (aborted() ? "aborted" : "GUIDED lost"));
    }
    const bool ok = surface(wp, curr_waypoint_index);
    return endTask(ok, ok ? "" : (aborted() ? "aborted" : "see log"));
  }

private:
  struct WaypointAction;  // defined with the mission state below

  // SURFACE: rise to contact, hold, descend back to the arrival depth.
  bool surface(const WaypointAction & wp, int curr_waypoint_index)
  {

    const double delta_z_cap = wp.rise_cap_m;
    const double hold_s = wp.hold_s;
    // Depth to come back to after the approach: where the vehicle is on arrival, in the same
    // frame as current_z_ (odom). curr_pose is the waypoint goal in the global frame (map),
    // which can be offset from odom in z and is not reached exactly with a loose z tolerance.
    const double pre_approach_z = current_z_.load();

    RCLCPP_INFO(
      logger_,
      "Waypoint %d: ice approach requested (delta_z_cap=%.2fm, hold_s=%.2fs, pre_approach_z=%.2fm)",
      curr_waypoint_index, delta_z_cap, hold_s, pre_approach_z);

    if (!isGuided()) {
      RCLCPP_ERROR(
        logger_, "Not in GUIDED mode at waypoint %d; aborting ice approach.", curr_waypoint_index);
      publishZeroTwist();
      return false;
    }
    setPhase(PHASE_RISE, 0.0, "rise cap " + fmt(delta_z_cap) + " m");

    auto depth_reached = [this, pre_approach_z]() {
        return std::abs(current_z_.load() - pre_approach_z) <= depth_tolerance_m_;
      };

    // --- RISE: ascend, ramping down near the ceiling, until firm contact or abort. ---
    bool rise_ok = true;
    const double rise_start_z = current_z_.load();
    const rclcpp::Time rise_start_t = clock_->now();
    while (rclcpp::ok()) {
      if (!isGuided()) {
        RCLCPP_ERROR(logger_, "GUIDED lost during RISE at waypoint %d.", curr_waypoint_index);
        rise_ok = false;
        break;
      }
      if (aborted()) {
        rise_ok = false;
        break;
      }
      if (touching_.load()) {
        break;
      }
      const double risen = current_z_.load() - rise_start_z;
      if (risen >= delta_z_cap) {
        RCLCPP_WARN(
          logger_,
          "RISE exceeded delta_z_m safety cap (%.2fm) without contact at waypoint %d; "
          "no ice present or sensor fault. Aborting.", delta_z_cap, curr_waypoint_index);
        rise_ok = false;
        break;
      }
      if ((clock_->now() - rise_start_t).seconds() > rise_timeout_s_) {
        RCLCPP_WARN(
          logger_, "RISE timed out (%.1fs) without contact at waypoint %d.",
          rise_timeout_s_, curr_waypoint_index);
        rise_ok = false;
        break;
      }
      // If the ultrasonic reading is invalid (stuck at 0.0) this ramp simply never
      // engages and RISE proceeds at rise_vel_ -- /ice_touch_detection/touching is the
      // authoritative contact signal (it has its own pressure/IMU fallback), this is
      // purely a "slow down before bumping" refinement.
      const float u = ultrasonic_m_.load();
      const double vz = (u > 0.0f && u <= crawl_dist_m_) ? crawl_vel_ : rise_vel_;
      publishTwist(vz);
      tick();
    }

    if (!rise_ok) {
      publishZeroTwist();
      // Operator abort: stay at this depth (the bridge holds it); no automatic descent.
      if (!aborted() && isGuided()) {
        setPhase(PHASE_DESCEND, 0.0, "no contact, back to the arrival depth");
        waitPhase(depth_reached, descend_timeout_s_, -std::abs(descend_vel_), "RISE-ABORT-DESCEND");
      }
      publishZeroTwist();
      return false;
    }

    // --- HOLD_CONTACT: light constant upward thrust (or zero velocity with hold_zero_vel) for
    // hold_s, one re-approach if lost. ---
    rclcpp::Time hold_start_t = clock_->now();
    bool contact_lost = false;
    rclcpp::Time contact_lost_t = clock_->now();
    bool reapproach_attempted = false;
    bool guided_lost_in_hold = false;
    setPhase(PHASE_HOLD, hold_s, "holding contact");

    while (rclcpp::ok()) {
      if (aborted()) {
        publishZeroTwist();
        return false;
      }
      if (!isGuided()) {
        RCLCPP_ERROR(logger_, "GUIDED lost during HOLD at waypoint %d.", curr_waypoint_index);
        guided_lost_in_hold = true;
        break;
      }
      const double elapsed = (clock_->now() - hold_start_t).seconds();
      if (elapsed >= hold_s) {
        break;
      }
      if (!touching_.load()) {
        if (!contact_lost) {
          contact_lost = true;
          contact_lost_t = clock_->now();
        }
        const double lost_for = (clock_->now() - contact_lost_t).seconds();
        if (lost_for > contact_lost_grace_s_ && !reapproach_attempted) {
          reapproach_attempted = true;
          RCLCPP_WARN(
            logger_, "Contact lost %.1fs during HOLD at waypoint %d; attempting one re-approach.",
            lost_for, curr_waypoint_index);
          setPhase(PHASE_REAPPROACH, 0.0, "contact lost, re-approaching");
          const bool regained = waitPhase(
            [this]() {return touching_.load();}, rise_timeout_s_, rise_vel_, "HOLD-REAPPROACH");
          if (!regained) {
            RCLCPP_WARN(
              logger_,
              "Re-approach failed to regain contact at waypoint %d; proceeding to DESCEND.",
              curr_waypoint_index);
            break;
          }
          contact_lost = false;
          // Re-base so the remaining loop credits time already spent holding.
          hold_start_t = clock_->now() - rclcpp::Duration::from_seconds(elapsed);
          setPhase(PHASE_HOLD, hold_s, "contact regained", elapsed);
          continue;
        }
      } else {
        contact_lost = false;
      }
      if (hold_zero_vel_) {
        publishZeroTwist();
      } else {
        publishTwist(press_vel_);
      }
      tick();
    }

    // --- DESCEND: back to the pre-approach navigation depth. ---
    publishZeroTwist();
    if (aborted()) {
      return false;
    }
    bool success = false;
    if (!guided_lost_in_hold) {
      setPhase(PHASE_DESCEND, 0.0, "back to the arrival depth");
      success = waitPhase(depth_reached, descend_timeout_s_, -std::abs(descend_vel_), "DESCEND");
      if (!success) {
        RCLCPP_WARN(
          logger_,
          "DESCEND did not reach pre-approach depth within %.1fs at waypoint %d; "
          "continuing anyway.", descend_timeout_s_, curr_waypoint_index);
      }
    }
    publishZeroTwist();
    return success;
  }

  rclcpp::Logger logger_{rclcpp::get_logger("ice_approach_task_executor")};
  rclcpp::Clock::SharedPtr clock_;

  double rise_vel_{};
  double press_vel_{};
  bool hold_zero_vel_{};
  double descend_vel_{};
  double crawl_dist_m_{};
  double crawl_vel_{};
  double depth_tolerance_m_{};
  double rise_timeout_s_{};
  double descend_timeout_s_{};
  double contact_lost_grace_s_{};
  double plain_waypoint_pause_ms_{};
  double cmd_rate_hz_{};
  std::string touching_topic_;
  std::string ultrasonic_topic_;
  std::string odom_topic_;
  std::string mode_topic_;
  std::string mission_topic_;
  double match_tolerance_m_{};
  std::string cmd_vel_topic_;
  std::string task_state_topic_;
  std::string abort_topic_;
  double abort_window_s_{};

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr touching_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr ultrasonic_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mode_sub_;
  rclcpp::Subscription<custom_msgs::msg::Mission>::SharedPtr mission_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<custom_msgs::msg::WaypointTaskState>::SharedPtr task_state_pub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr abort_sub_;

  // Last abort request and the current task's start (steady clock, ns).
  std::atomic<int64_t> abort_ns_{0};
  int64_t task_start_ns_{0};

  // Current waypoint task, for /mission/task_state (only touched on the follower's thread).
  static constexpr uint8_t PHASE_PAUSE = custom_msgs::msg::WaypointTaskState::PHASE_PAUSE;
  static constexpr uint8_t PHASE_WAIT = custom_msgs::msg::WaypointTaskState::PHASE_WAIT;
  static constexpr uint8_t PHASE_RISE = custom_msgs::msg::WaypointTaskState::PHASE_RISE;
  static constexpr uint8_t PHASE_HOLD = custom_msgs::msg::WaypointTaskState::PHASE_HOLD;
  static constexpr uint8_t PHASE_REAPPROACH = custom_msgs::msg::WaypointTaskState::PHASE_REAPPROACH;
  static constexpr uint8_t PHASE_DESCEND = custom_msgs::msg::WaypointTaskState::PHASE_DESCEND;
  static constexpr uint8_t PHASE_DONE = custom_msgs::msg::WaypointTaskState::PHASE_DONE;
  static constexpr uint8_t PHASE_FAILED = custom_msgs::msg::WaypointTaskState::PHASE_FAILED;
  custom_msgs::msg::WaypointTaskState task_;
  std::chrono::steady_clock::time_point phase_start_;
  std::chrono::steady_clock::time_point last_report_;

  std::atomic<bool> touching_{false};
  std::atomic<float> ultrasonic_m_{0.0f};
  std::atomic<double> current_z_{0.0};
  mutable std::mutex mode_mutex_;
  std::string current_mode_{"UNKNOWN"};

  // Active mission (from /mission/active), written by the node's spin thread and read by
  // processAtWaypoint on the follower's thread.
  struct WaypointAction
  {
    double x{}, y{};
    uint8_t action{custom_msgs::msg::MissionWaypoint::ACTION_PASS};
    double hold_s{};
    double rise_cap_m{};
    int index{-1};  // 0-based index in the mission
  };
  std::mutex mission_mutex_;
  std::vector<WaypointAction> mission_wps_;
  std::string mission_name_;
  std::string mission_id_;
  bool mission_transformed_{false};

  void onMission(custom_msgs::msg::Mission::ConstSharedPtr msg)
  {
    std::vector<WaypointAction> wps;
    wps.reserve(msg->waypoints.size());
    for (const auto & w : msg->waypoints) {
      wps.push_back({w.position.x, w.position.y, w.action, w.hold_s, w.rise_cap_m});
    }
    {
      std::lock_guard<std::mutex> lk(mission_mutex_);
      mission_wps_ = std::move(wps);
      mission_name_ = msg->name;
      mission_id_ = msg->id;
      mission_transformed_ = msg->transformed;
    }
    RCLCPP_INFO(
      logger_, "Mission %s (id %s): %zu waypoints%s", msg->name.c_str(), msg->id.c_str(),
      msg->waypoints.size(), msg->transformed ? "" : " (not transformed yet)");
  }

  // Mission waypoint with the nearest map XY to the goal, if within match_tolerance_m.
  bool matchWaypoint(
    const geometry_msgs::msg::PoseStamped & goal, int follower_index, WaypointAction & out)
  {
    std::lock_guard<std::mutex> lk(mission_mutex_);
    if (mission_wps_.empty() || !mission_transformed_) {
      RCLCPP_WARN(
        logger_, "Goal %d: no transformed mission on %s; plain pause.", follower_index,
        mission_topic_.c_str());
      return false;
    }
    size_t best = 0;
    double best_d = INFINITY;
    bool index_match = false;
    for (size_t i = 0; i < mission_wps_.size(); ++i) {
      const double d = std::hypot(
        mission_wps_[i].x - goal.pose.position.x, mission_wps_[i].y - goal.pose.position.y);
      if (d > match_tolerance_m_) {
        if (!index_match && d < best_d) {
          best_d = d;   // only for the "nothing close" message
          best = i;
        }
        continue;
      }
      const bool same_index = follower_index >= 0 && static_cast<size_t>(follower_index) == i;
      // Within tolerance: the follower's own index wins; otherwise the nearest one.
      if (same_index || (!index_match && (best_d > match_tolerance_m_ || d < best_d))) {
        best_d = d;
        best = i;
        index_match = index_match || same_index;
      }
    }
    if (best_d > match_tolerance_m_) {
      RCLCPP_WARN(
        logger_,
        "Goal %d (%.2f, %.2f) is %.2f m from the nearest waypoint of mission %s (> %.2f m); "
        "plain pause. Datum moved or the goal is not from this mission?",
        follower_index, goal.pose.position.x, goal.pose.position.y, best_d,
        mission_name_.c_str(), match_tolerance_m_);
      return false;
    }
    out = mission_wps_[best];
    out.index = static_cast<int>(best);
    static const char * names[] = {"pass", "wait", "surface"};
    RCLCPP_INFO(
      logger_, "Goal %d = waypoint %zu of mission %s (%.2f m): %s", follower_index, best + 1,
      mission_name_.c_str(), best_d, out.action < 3 ? names[out.action] : "?");
    return true;
  }

  // WAIT: no cmd_vel for hold_s -> the mavlink bridge watchdog holds position and depth.
  bool holdPosition(double hold_s, int follower_index)
  {
    const double total_s = std::max(hold_s, plain_waypoint_pause_ms_ / 1000.0);
    RCLCPP_INFO(logger_, "Goal %d: holding position for %.1f s", follower_index, total_s);
    setPhase(PHASE_WAIT, total_s, "holding position");
    const rclcpp::Time start = clock_->now();
    while (rclcpp::ok() && (clock_->now() - start).seconds() < total_s) {
      if (!isGuided()) {
        RCLCPP_ERROR(logger_, "GUIDED lost during WAIT at goal %d.", follower_index);
        return false;
      }
      if (aborted()) {
        return false;
      }
      tick();
    }
    return true;
  }

  // Plain pause (PASS / unmatched goal), ended early by an abort.
  bool plainPause()
  {
    const double total_s = plain_waypoint_pause_ms_ / 1000.0;
    setPhase(PHASE_PAUSE, total_s, "");
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(total_s);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < end) {
      if (aborted()) {
        return false;
      }
      tick();
    }
    return true;
  }

  // ---- task state reporting + abort

  static int64_t steadyNs()
  {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  // An abort during this task, or at most abort_window_s before it started.
  bool aborted() const
  {
    const int64_t a = abort_ns_.load();
    return a != 0 && a >= task_start_ns_ - static_cast<int64_t>(abort_window_s_ * 1e9);
  }

  static std::string fmt(double v)
  {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.1f", v);
    return buf;
  }

  void beginTask(int mission_index, int follower_index)
  {
    task_ = custom_msgs::msg::WaypointTaskState();
    {
      std::lock_guard<std::mutex> lk(mission_mutex_);
      task_.mission_id = mission_index >= 0 ? mission_id_ : "";
    }
    task_.mission_index = mission_index;
    task_.follower_index = follower_index;
  }

  void setPhase(uint8_t phase, double duration_s, const std::string & detail, double elapsed_s = 0.0)
  {
    task_.phase = phase;
    task_.duration_s = static_cast<float>(duration_s);
    task_.detail = detail;
    phase_start_ = std::chrono::steady_clock::now() -
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(elapsed_s));
    report();
  }

  bool endTask(bool ok, const std::string & detail)
  {
    publishZeroTwist();
    setPhase(ok ? PHASE_DONE : PHASE_FAILED, 0.0, detail);
    return ok;
  }

  void report()
  {
    last_report_ = std::chrono::steady_clock::now();
    task_.header.stamp = clock_->now();
    task_.elapsed_s = static_cast<float>(
      std::chrono::duration<double>(last_report_ - phase_start_).count());
    task_state_pub_->publish(task_);
  }

  // One control period; re-publishes the task state at 2 Hz.
  void tick()
  {
    sleepTick();
    if (std::chrono::steady_clock::now() - last_report_ >= std::chrono::milliseconds(500)) {
      report();
    }
  }

  bool isGuided() const
  {
    std::lock_guard<std::mutex> lk(mode_mutex_);
    return current_mode_ == "GUIDED";
  }

  void publishTwist(double vz)
  {
    geometry_msgs::msg::Twist msg;
    msg.linear.z = vz;
    cmd_vel_pub_->publish(msg);
  }

  void publishZeroTwist() {publishTwist(0.0);}

  void sleepTick()
  {
    std::this_thread::sleep_for(std::chrono::duration<double>(1.0 / cmd_rate_hz_));
  }

  // Publish vz_cmd at cmd_rate_hz_ until done_cond() is true, timeout_s elapses, or
  // GUIDED is lost. Returns whether done_cond() was satisfied.
  bool waitPhase(
    const std::function<bool()> & done_cond,
    double timeout_s,
    double vz_cmd,
    const char * phase_name)
  {
    const rclcpp::Time start = clock_->now();
    while (rclcpp::ok()) {
      if (!isGuided()) {
        RCLCPP_ERROR(logger_, "GUIDED lost during %s", phase_name);
        return false;
      }
      if (done_cond()) {
        return true;
      }
      if (aborted()) {
        publishZeroTwist();
        return false;
      }
      if ((clock_->now() - start).seconds() > timeout_s) {
        RCLCPP_WARN(logger_, "%s timed out after %.1fs", phase_name, timeout_s);
        return false;
      }
      publishTwist(vz_cmd);
      tick();
    }
    return false;
  }
};

}  // namespace orca_nav2

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(orca_nav2::IceApproachTaskExecutor, nav2_core::WaypointTaskExecutor)

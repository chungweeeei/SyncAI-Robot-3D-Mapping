#ifndef SYNCAI_MAPPING__PGO_NODE_HPP_
#define SYNCAI_MAPPING__PGO_NODE_HPP_

// The ROS shell around the pose graph (pgos/pose_graph_optimizer.*): cloud+odom intake, the 50 ms
// timer that feeds the graph and broadcasts map -> local_frame, the "map so far" merge worker and
// its file hand-off, and the run services start_mapping / resume_mapping / reset_mapping /
// save_maps, with the run state latched on mapping_status.
//
// The ROS surface (node pgo_node at /<robot_id>/pgo, its services, topics, TF, the
// /dev/shm/syncai_pgo/<robot_id> hand-off and the save_maps layout) is a contract with the
// Workspace's session specs and the backend.

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include <pcl_conversions/pcl_conversions.h>
#include <sys/types.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/string.hpp"
#include "syncai_common/msg/mapping_status.hpp"
#include "syncai_common/srv/reset_lio.hpp"
#include "syncai_common/srv/reset_mapping.hpp"
#include "syncai_common/srv/resume_mapping.hpp"
#include "syncai_common/srv/save_maps.hpp"
#include "syncai_common/srv/start_mapping.hpp"
#include "syncai_mapping/dynamic_removal/remover.hpp"
#include "syncai_mapping/map_clean_launcher.hpp"
#include "syncai_mapping/map_cloud_handoff.hpp"
#include "syncai_mapping/pgos/commons.h"
#include "syncai_mapping/pgos/keyframe_images.h"
#include "syncai_mapping/pgos/pose_graph_optimizer.h"
#include "syncai_mapping/pgos/session_aligner.h"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace syncai_mapping
{

struct NodeConfig
{
  // Inputs, frames and the LIO reset service: not parameters, derived by loadParameters() from the
  // namespace so they always match syncai_pointlio at /<robot_id>/pointlio.
  std::string cloud_topic;
  std::string odom_topic;
  std::string map_frame = "map";
  std::string local_frame;
  // The "map so far" merge (see publishMapCloud).
  double map_cloud_resolution = 0.2;
  double map_cloud_pub_period = 3.0;
  // File hand-off directory, a tmpfs shared with the backend's container (`ipc: host` on both: a
  // private /dev/shm is 64 MB, too small for two merges of a large site). The launch appends
  // /<robot_id> so two robots on one host never share it.
  std::string map_cloud_dir = "/dev/shm/syncai_pgo";
  std::string lio_reset_service;
  // Come up MAPPING instead of IDLE: the escape hatch for bag replays. False (the mapping
  // session's case): nothing reaches the graph until start_mapping.
  bool start_on_launch = false;
  // resume_mapping: the scans its alignment is made from. The first resume_align_skip_scans pairs
  // after the LIO reset are passed over (pointlio's first frames only seed its map and its filter
  // is still settling), the next resume_align_scans are accumulated through their odometry poses
  // into one cloud, and the whole wait, IMU initialisation included, gives up after
  // resume_align_timeout_sec.
  int resume_align_scans = 10;
  int resume_align_skip_scans = 5;
  double resume_align_timeout_sec = 15.0;
  // The alignment itself (pgos/session_aligner.h). Its registration settings follow the loop_*
  // parameters; the rest are resume_* parameters.
  SessionAlignerConfig resume_aligner;
  // A resume without a hint first tries the pose the nav session's localizer last saved
  // (pgos/last_pose_file.h), when that file is for the map being resumed: the usual way here is
  // "navigate on the map, switch to mapping, resume", and then the robot stands where that file
  // says. "" = never (the launch sets the path; a node run bare has none). The robot must
  // register within the radius / yaw of it, tighter than an operator's hint: a pose saved by a
  // localizer is right to centimetres or it is stale, and a stale one goes on to the search.
  bool resume_use_last_pose = true;
  std::string resume_last_pose_file;
  double resume_last_pose_radius_m = 1.0;
  double resume_last_pose_yaw_deg = 20.0;
  // The camera a keyframe's frame is kept from (images/ of a save, which clean_map colours
  // map_rgb.pcd from). Names under the robot's namespace, as the inputs above; an empty
  // image_topic (the default, and the M20's) = no camera, and nothing is subscribed.
  std::string image_topic;
  std::string camera_info_topic;
  // The URDF link the keyframes' body frame is (the G23's lidar_top_imu): the camera's mount is
  // read from TF against it.
  std::string camera_body_frame;
  // Seconds from a frame's exposure to its stamp.
  double image_latency_sec = 0.0;
  // A keyframe takes the frame nearest its own time, when one is within this, s.
  double image_max_dt_sec = 0.05;
  // Post-save cleaning (see startMapClean). dynamic_removal::Params documents each parameter.
  bool map_clean_enabled = true;
  int map_clean_nice = 10;
  dynamic_removal::Params map_clean;
};

// One synchronised cloud+odom pair: pose decoded, cloud still the ROS message, because
// pcl::fromROSMsg copies a whole lidar frame and timerCB does it only for a keyframe.
struct PendingPair
{
  PoseWithTime pose;
  sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud_msg;
};

struct NodeState
{
  std::mutex message_mutex;
  // The newest untaken pair. One slot, not a queue: syncCB overwrites it, timerCB moves it out,
  // so a busy timerCB never accumulates decoded frames.
  std::optional<PendingPair> latest_pair;
  // -1.0 = no message seen yet.
  double last_message_time = -1.0;

  // The intake gate. Atomics so syncCB's hot path takes no m_pgo_mutex and there is no lock
  // ordering to get wrong.
  //
  // phase is a MappingStatus constant; only MAPPING lets a pair in. IDLE: before start_mapping
  // and after a successful save_maps. RESETTING: inside start_mapping / reset_mapping while
  // pointlio resets, so nothing it publishes meanwhile can reach the graph. Stored only under
  // m_pgo_mutex; loads need no lock.
  //
  // accept_after_time drops the old run's tail still held by the synchroniser; both sides are
  // lidar header stamps, so the comparison is exact. last_seen_time is the stamp of the last
  // pair seen, accepted or not: the boundary for a start_mapping without reset_lio.
  std::atomic<uint8_t> phase{syncai_common::msg::MappingStatus::IDLE};
  std::atomic<double> accept_after_time{-1.0};
  std::atomic<double> last_seen_time{-1.0};

  // resume_mapping's alignment scans: the one case where pairs are kept while RESETTING. The
  // phase alone cannot gate them, since RESETTING begins before the LIO reset has said where the
  // old stream ends: `collecting` is raised only once collect_after_time holds that boundary
  // (the time is stored first). syncCB appends under message_mutex and wakes the service thread
  // through collected_cv when collect_wanted pairs are in; the first collect_skip are dropped.
  std::atomic<bool> collecting{false};
  std::atomic<double> collect_after_time{-1.0};
  size_t collect_skip = 0;
  size_t collect_wanted = 0;
  size_t collect_seen = 0;
  double collect_last_time = -1.0;
  std::vector<PendingPair> collected;
  std::condition_variable collected_cv;
};

class PGONode : public rclcpp::Node
{
public:
  PGONode();
  ~PGONode();

private:
  // ---- The file hand-off: MapCloudHandoff has the files, the publishers are here ----
  void setupMapCloudDir();
  void clearMapCloudDir();
  void publishMapCloudNotice(
    uint64_t seq, const std::string & path, size_t points, const std::string & prior_path,
    size_t prior_points, const builtin_interfaces::msg::Time & time);
  // .tmp + rename; false (logged) on any failure, never a throw: it runs on the merge worker.
  bool writeMapCloudFile(const CloudType & cloud, const std::filesystem::path & final_path);
  void writeAndAnnounceMapCloud(
    const CloudType & merged, uint64_t seq, const builtin_interfaces::msg::Time & time);

  // Declares every parameter with the struct default as its default. Read once at startup.
  void loadParameters();

  // Intake: one synchronised cloud+odom pair, gated by the run state.
  void syncCB(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr & cloud_msg,
    const nav_msgs::msg::Odometry::ConstSharedPtr & odom_msg);

  void sendBroadCastTF(builtin_interfaces::msg::Time & time);
  // IDLE stand-in for sendBroadCastTF: identity map -> local_frame, no m_pgo access (no lock).
  // Keeps the console's live scan, which needs this TF, visible before Start.
  void sendIdentityTF(const builtin_interfaces::msg::Time & time);
  void publishLoopMarkers(builtin_interfaces::msg::Time & time);

  // Publishes mapping_status. Lock-free (atomics only), so callable from anywhere.
  void publishStatus();
  void statusTimerCB();

  // ---- The post-save map cleaning --------------------------------------------
  // Spawn `clean_map <map_dir>` detached, after the save has ended the run. Returns the sentence
  // appended to the save's message ("" when disabled). Never fails the save. `octomap` is this
  // save's choice (SaveMaps' octomap, its DEFAULT already resolved to map_clean_octomap).
  std::string startMapClean(const std::filesystem::path & map_dir, bool have_patches, bool octomap);
  // Record a clean that could not start in the sidecar; returns the sentence.
  std::string failMapClean(
    const std::filesystem::path & map_dir, const std::string & started_at,
    const std::string & error);
  // waitpid(WNOHANG) every spawned clean; one log line per outcome. 1 Hz.
  void reapMapCleans();
  // SIGTERM any clean still running on map_dir before a new save replaces its input. Not waited
  // for; clean_map's poses.txt fingerprint keeps it from renaming over the new save.
  void stopMapCleanFor(const std::filesystem::path & map_dir);

  // 50 ms timer: keyframe selection, loop search, smoothing, TF, outputs.
  void timerCB();

  // ---- Camera frames for the keyframes ----
  void imageCB(sensor_msgs::msg::CompressedImage::ConstSharedPtr msg);
  // Hands each keyframe still waiting its frame, once no nearer one can come; `all`: now, from
  // what has arrived (a save). Under m_pgo_mutex.
  void settleKeyImages(bool all);
  // The camera as it is now: its camera_info and its mount from TF. Without one, `why`.
  std::optional<CameraRecord> liveCamera(std::string & why);
  // One line at the start of a run: whether its keyframes will have frames, and why not.
  void logCamera(const char * tag);

  // The "map so far" merge: claimed on the timer thread, run on the worker.
  void publishMapCloud(builtin_interfaces::msg::Time & time);
  void mergeAndPublishMapCloud(
    std::vector<KeyPoseWithCloud> snapshot, size_t prior_count, builtin_interfaces::msg::Time time,
    uint64_t seq);
  void publishEmptyMapCloud(const builtin_interfaces::msg::Time & time);
  void publishLoopMarkerDeleteAll();

  // start_mapping, resume_mapping and reset_mapping share one MutuallyExclusive group (so they
  // serialise) and block on the ResetLIO client; save_maps shares the timer's group.
  void startMappingCB(
    const std::shared_ptr<syncai_common::srv::StartMapping::Request> request,
    std::shared_ptr<syncai_common::srv::StartMapping::Response> response);
  // IDLE -> MAPPING with a saved map loaded and the new run placed in its frame; see
  // ResumeMapping.srv for the contract and README, "Resuming a saved map".
  void resumeMappingCB(
    const std::shared_ptr<syncai_common::srv::ResumeMapping::Request> request,
    std::shared_ptr<syncai_common::srv::ResumeMapping::Response> response);
  void resetMappingCB(
    const std::shared_ptr<syncai_common::srv::ResetMapping::Request> request,
    std::shared_ptr<syncai_common::srv::ResetMapping::Response> response);
  void saveMapsCB(
    const std::shared_ptr<syncai_common::srv::SaveMaps::Request> request,
    std::shared_ptr<syncai_common::srv::SaveMaps::Response> response);

  // The cleans spawned and not yet reaped. Touched only by saveMapsCB and statusTimerCB (same
  // default MutuallyExclusive group, so no lock) and the destructor, which only logs them.
  MapCleanLauncher m_clean_launcher;
  // One start / resume / reset in flight, from its first check to its return. It claims
  // m_transitioning (a second one is refused, not queued), pauses the run, and on the way out,
  // whichever way that is, an early return or an exception, undoes what was not committed: the
  // phase goes back to what it was, a scan collection is stopped and the claim is released.
  class RunTransition
  {
  public:
    explicit RunTransition(PGONode & node);
    ~RunTransition();
    RunTransition(const RunTransition &) = delete;
    RunTransition & operator=(const RunTransition &) = delete;
    // False: another start / resume / reset is running, and this one must change nothing.
    bool claimed() const { return m_claimed; }
    // The pause: RESETTING, stored under m_pgo_mutex, when the phase is `required`; then the
    // status is published. False, with nothing changed, when it is not. saveMapsCB stores IDLE
    // under the same mutex, so a racing reset either waits behind the save or finds IDLE and is
    // refused -- it never pauses the run the save just ended.
    bool pause(uint8_t required);
    // The new run is in place: called with m_pgo_mutex held, beside the store of its phase.
    void commit() { m_committed = true; }

  private:
    PGONode & m_node;
    bool m_claimed;
    bool m_paused = false;
    bool m_committed = false;
    uint8_t m_previous = syncai_common::msg::MappingStatus::IDLE;
  };
  // The sequence start_mapping (required_phase IDLE) and reset_mapping (MAPPING) share: pause,
  // reset the LIO, rebuild the graph, resume. On false, `message` says why and the state is
  // unchanged; on true the node is MAPPING. `dropped` counts the run's own keyframes, `unloaded`
  // those of the saved map a resumed run held (only freed: they are on disk).
  bool beginRun(
    bool reset_lio, uint8_t required_phase, std::string & message, double & last_odom_time,
    uint32_t & dropped, uint32_t & unloaded);
  // The ResetLIO round trip, shared by beginRun and resumeMappingCB: wait for the service, call
  // it, wait for the answer. On false, `message` says why (ending in `kept`) and the LIO was not
  // reset. Never called with m_pgo_mutex held.
  bool resetLio(
    const char * tag, const char * kept, std::string & message, double & last_odom_time);
  // resume_mapping's scans (see NodeState::collecting): the pairs stamped after `boundary`, less
  // the first few. Blocks until they are in or resume_align_timeout_sec has passed; false then.
  // Never called with m_pgo_mutex held: the timer shares syncCB's callback group and takes that
  // mutex for its whole body, so holding it here would keep every pair from arriving.
  bool collectAlignmentPairs(double boundary, std::vector<PendingPair> & pairs);
  // Turn "a run" into "no run"; caller holds m_pgo_mutex. Joins the merge worker, replaces the
  // optimizer, empties the buffer and counters, publishes the empty map (clearing /dev/shm) and
  // deletes the loop markers. Does NOT touch phase: the caller stores IDLE or MAPPING.
  void stopRunLocked(const builtin_interfaces::msg::Time & now);

  NodeConfig m_node_config;
  PoseGraphOptimizerConfig m_pgo_config;
  NodeState m_state;
  std::shared_ptr<PoseGraphOptimizer> m_pgo;
  rclcpp::TimerBase::SharedPtr m_timer;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr m_loop_marker_pub;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_map_cloud_pub;
  // The merge worker. busy is claimed by publishMapCloud (timer thread) and released by
  // mergeAndPublishMapCloud as its last act; the thread is joined only while busy is false (or in
  // the destructor / stopRunLocked).
  std::atomic<bool> m_map_cloud_busy{false};
  double m_last_map_cloud_time = 0.0;
  std::thread m_map_cloud_thread;
  // The file hand-off. m_map_cloud_seq is touched only under m_pgo_mutex; the worker gets a copy.
  // m_handoff.ok() false: the directory could not be created, file output is off (PointCloud2
  // unaffected).
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_map_cloud_file_pub;
  uint64_t m_map_cloud_seq = 0;
  MapCloudHandoff m_handoff;
  // A resumed run's saved map, merged once and handed off as its own file (prior_path in the
  // notice): its keyframes are frozen, so the merge cannot change during the run. Touched only by
  // the merge worker, and by stopRunLocked after it has joined the worker.
  CloudType::Ptr m_prior_merged;
  std::string m_prior_cloud_path;
  size_t m_prior_cloud_points = 0;
  rclcpp::Service<syncai_common::srv::SaveMaps>::SharedPtr m_save_map_srv;
  // mapping_status and its counters: mirrors of keyPoses().size() / historyPairs().size(), written
  // under m_pgo_mutex so publishStatus never needs the lock.
  rclcpp::Publisher<syncai_common::msg::MappingStatus>::SharedPtr m_status_pub;
  rclcpp::TimerBase::SharedPtr m_status_timer;
  std::atomic<uint32_t> m_key_pose_count{0};
  std::atomic<uint32_t> m_loop_count{0};
  rclcpp::CallbackGroup::SharedPtr m_srv_cb_group;
  rclcpp::CallbackGroup::SharedPtr m_cli_cb_group;
  rclcpp::Service<syncai_common::srv::StartMapping>::SharedPtr m_start_srv;
  rclcpp::Service<syncai_common::srv::ResumeMapping>::SharedPtr m_resume_srv;
  rclcpp::Service<syncai_common::srv::ResetMapping>::SharedPtr m_reset_srv;
  rclcpp::Client<syncai_common::srv::ResetLIO>::SharedPtr m_lio_reset_cli;
  // Rejects a concurrent start / resume / reset rather than queueing it, which would read a
  // boundary the first had invalidated. Belt and braces: the handlers already share a
  // MutuallyExclusive group.
  std::atomic<bool> m_transitioning{false};
  // The directory a resumed run's saved map was read from, empty for a run begun empty. A save
  // into it is refused: save_maps empties patches/ before it writes, and those patches are the
  // only copy of what this run was resumed from. Under m_pgo_mutex, like m_pgo.
  std::filesystem::path m_prior_dir;
  // Guards m_pgo, which is REPLACED (not mutated) on start/reset/save, so readers must be excluded
  // too. Needed because main() runs a MultiThreadedExecutor. Held by:
  //
  //   timerCB      whole body (graph updates, TF broadcast, merge-worker handshake)
  //   saveMapsCB   whole body (it serialises what a reset would destroy, then -> IDLE)
  //   beginRun     phase 1 (precondition + RESETTING store) and phase 3 -- NEVER while waiting
  //                on the LIO future, which would stall the TF broadcast for seconds
  //   resumeMappingCB  the same two moments (the pause, and the swap to the loaded optimizer),
  //                never across the load, the LIO reset, the scan collection or the alignment
  //
  // Every store to m_state.phase happens under it, which makes the precondition checks exact.
  std::mutex m_pgo_mutex;
  message_filters::Subscriber<sensor_msgs::msg::PointCloud2> m_cloud_sub;
  message_filters::Subscriber<nav_msgs::msg::Odometry> m_odom_sub;
  std::shared_ptr<tf2_ros::TransformBroadcaster> m_tf_broadcaster;
  std::shared_ptr<message_filters::Synchronizer<message_filters::sync_policies::ApproximateTime<
    sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>>>
    m_sync;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr m_image_sub;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr m_camera_info_sub;
  std::shared_ptr<tf2_ros::Buffer> m_tf_buffer;
  std::shared_ptr<tf2_ros::TransformListener> m_tf_listener;
  // The frames of the last kImageBufferSec, by stamp, and the camera's latched info.
  std::mutex m_image_mutex;
  std::deque<sensor_msgs::msg::CompressedImage::ConstSharedPtr> m_images;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr m_camera_info;
  // (keyframe index, its time) of the keyframes still without a frame. Under m_pgo_mutex.
  std::deque<std::pair<size_t, double>> m_image_pending;
  // Experiment (env PGO_AHRS_TOPIC): the vendor IMU's orientation as (stamp, up in the body).
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr m_ahrs_sub;
  std::mutex m_ahrs_mutex;
  std::deque<std::pair<double, Eigen::Vector3d>> m_ahrs;
};

}  // namespace syncai_mapping

#endif  // SYNCAI_MAPPING__PGO_NODE_HPP_

/**
 * H2 Stand ↔ Semi-Squat Example
 *
 * Uses ROS2 lowcmd to execute the following sequence entirely in FSM_MANUAL:
 *
 *   GAIN_RAMP   (2 s) — ramp KP/KD 0→full at captured pose (safe entry)
 *   STAND_UP    (3 s) — smoothlerp current pose → POSE_STAND
 *                       replicates what FSM_STAND_UP does via loco client
 *   HOLD_STAND  (2 s) — hold POSE_STAND
 *   SQUAT       (3 s) — smoothlerp POSE_STAND → POSE_SEMI_SQUAT
 *   HOLD_SQUAT  (2 s) — hold POSE_SEMI_SQUAT
 *   STAND_AGAIN (3 s) — smoothlerp POSE_SEMI_SQUAT → POSE_STAND
 *   DONE              — hold POSE_STAND indefinitely
 *
 * Poses are taken verbatim from ~/topstar_h2/src/h2_fsm.c.
 * POSE_SEMI_SQUAT is the midpoint between POSE_STAND and POSE_SQUAT.
 *
 * Gains mirror h2_fsm.c::apply_leg_pose() and hold_upper_body().
 *
 * Usage:
 *   source ~/topstar_ros2/setup.sh
 *   ros2 run topstar_ros2_h2_example h2_stand_squat_example
 */
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>

#include "common/motor_crc_hg.h"
#include "h2/h2_loco_client.hpp"
#include "rclcpp/rclcpp.hpp"
#include "topstar_hg/msg/low_cmd.hpp"
#include "topstar_hg/msg/low_state.hpp"

// ── Constants ────────────────────────────────────────────────────────────────

constexpr int H2_NUM_MOTOR = 29;

const auto HG_CMD_TOPIC   = "lowcmd";
const auto HG_STATE_TOPIC = "lowstate";

// ── Joint indices (matches h2_robot_config.h H2JointIndex) ──────────────────

enum H2JointIndex {
  LEFT_HIP_PITCH    =  0, LEFT_HIP_ROLL     =  1, LEFT_HIP_YAW      =  2,
  LEFT_KNEE         =  3, LEFT_ANKLE_PITCH   =  4, LEFT_ANKLE_ROLL   =  5,
  RIGHT_HIP_PITCH   =  6, RIGHT_HIP_ROLL     =  7, RIGHT_HIP_YAW     =  8,
  RIGHT_KNEE        =  9, RIGHT_ANKLE_PITCH  = 10, RIGHT_ANKLE_ROLL  = 11,
  WAIST_YAW         = 12,
  HEAD_YAW          = 13, HEAD_PITCH         = 14,
  LEFT_SHOULDER_PITCH  = 15, LEFT_SHOULDER_ROLL  = 16, LEFT_SHOULDER_YAW  = 17,
  LEFT_ELBOW        = 18, LEFT_WRIST_YAW     = 19, LEFT_WRIST_PITCH   = 20,
  LEFT_WRIST_ROLL   = 21,
  RIGHT_SHOULDER_PITCH = 22, RIGHT_SHOULDER_ROLL = 23, RIGHT_SHOULDER_YAW = 24,
  RIGHT_ELBOW       = 25, RIGHT_WRIST_YAW    = 26, RIGHT_WRIST_PITCH  = 27,
  RIGHT_WRIST_ROLL  = 28,
};

// ── Poses (from ~/topstar_h2/src/h2_fsm.c) ──────────────────────────────────
// Order: L_HipP  L_HipR  L_HipY  L_Knee  L_AnkleP  L_AnkleR
//        R_HipP  R_HipR  R_HipY  R_Knee  R_AnkleP  R_AnkleR

constexpr std::array<float, 12> POSE_STAND = {
    0.0f,  0.0f, 0.0f,  0.2f, -0.05f, 0.0f,
    0.0f,  0.0f, 0.0f,  0.2f, -0.05f, 0.0f,
};

// POSE_SEMI_SQUAT: midpoint between POSE_STAND and the full-squat pose
// Full squat: hip_pitch=-0.8, knee=1.6, ankle_pitch=-0.65
// Mid:        hip_pitch=-0.4, knee=0.9, ankle_pitch=-0.35
constexpr std::array<float, 12> POSE_SEMI_SQUAT = {
    -0.4f, 0.0f, 0.0f,  0.9f, -0.35f, 0.0f,
    -0.4f, 0.0f, 0.0f,  0.9f, -0.35f, 0.0f,
};

// Leg joint indices in the same order as the pose arrays above
constexpr std::array<int, 12> LEG_JOINTS = {
    LEFT_HIP_PITCH,  LEFT_HIP_ROLL,  LEFT_HIP_YAW,
    LEFT_KNEE,       LEFT_ANKLE_PITCH, LEFT_ANKLE_ROLL,
    RIGHT_HIP_PITCH, RIGHT_HIP_ROLL, RIGHT_HIP_YAW,
    RIGHT_KNEE,      RIGHT_ANKLE_PITCH, RIGHT_ANKLE_ROLL,
};

// ── Per-joint gains (mirrors h2_fsm.c apply_leg_pose / hold_upper_body) ─────

struct JointGains { float kp; float kd; };

static JointGains leg_gains(int joint_id) {
  switch (joint_id) {
    case LEFT_KNEE:  case RIGHT_KNEE:         return {150.0f, 8.0f};
    case LEFT_HIP_ROLL:   case RIGHT_HIP_ROLL:
    case LEFT_HIP_YAW:    case RIGHT_HIP_YAW:
    case LEFT_ANKLE_ROLL: case RIGHT_ANKLE_ROLL: return {40.0f, 2.0f};
    default:                                  return {100.0f, 5.0f};
  }
}

// Upper-body neutral hold — mirrors h2_fsm.c hold_upper_body()
struct UpperBodyJoint { int index; float kp; float kd; };
constexpr std::array<UpperBodyJoint, 17> UPPER_BODY = {{
  {WAIST_YAW,           60.0f, 3.0f},
  {HEAD_YAW,            20.0f, 1.0f}, {HEAD_PITCH,           20.0f, 1.0f},
  {LEFT_SHOULDER_PITCH, 30.0f, 1.5f}, {LEFT_SHOULDER_ROLL,  30.0f, 1.5f},
  {LEFT_SHOULDER_YAW,   30.0f, 1.5f}, {LEFT_ELBOW,          30.0f, 1.5f},
  {LEFT_WRIST_YAW,      20.0f, 1.0f}, {LEFT_WRIST_PITCH,    20.0f, 1.0f},
  {LEFT_WRIST_ROLL,     20.0f, 1.0f},
  {RIGHT_SHOULDER_PITCH,30.0f, 1.5f}, {RIGHT_SHOULDER_ROLL, 30.0f, 1.5f},
  {RIGHT_SHOULDER_YAW,  30.0f, 1.5f}, {RIGHT_ELBOW,         30.0f, 1.5f},
  {RIGHT_WRIST_YAW,     20.0f, 1.0f}, {RIGHT_WRIST_PITCH,   20.0f, 1.0f},
  {RIGHT_WRIST_ROLL,    20.0f, 1.0f},
}};

// ── DataBuffer (thread-safe single-slot) ────────────────────────────────────

template <typename T>
class DataBuffer {
 public:
  void SetData(const T& v) {
    std::lock_guard<std::mutex> lk(mutex_);
    data_ = std::make_shared<T>(v);
  }
  std::shared_ptr<const T> GetData() {
    std::lock_guard<std::mutex> lk(mutex_);
    return data_;
  }
 private:
  std::shared_ptr<T> data_;
  std::mutex mutex_;
};

// ── Motor state / command structs ────────────────────────────────────────────

struct MotorState {
  std::array<float, H2_NUM_MOTOR> q  = {};
  std::array<float, H2_NUM_MOTOR> dq = {};
};

struct MotorCommand {
  std::array<float, H2_NUM_MOTOR> q_target = {};
  std::array<float, H2_NUM_MOTOR> kp       = {};
  std::array<float, H2_NUM_MOTOR> kd       = {};
  // dq_target and tau_ff stay zero throughout
};

// ── Phase state machine ──────────────────────────────────────────────────────

enum class Phase {
  INIT,         // wait for Manual mode + first LowState
  GAIN_RAMP,    // 2 s: gain 0→full, hold captured pose
  STAND_UP,     // 3 s: lerp initial_pose → POSE_STAND  (emulates FSM_STAND_UP)
  HOLD_STAND,   // 2 s: hold POSE_STAND
  SQUAT,        // 3 s: lerp POSE_STAND → POSE_SEMI_SQUAT
  HOLD_SQUAT,   // 2 s: hold POSE_SEMI_SQUAT
  STAND_AGAIN,  // 3 s: lerp POSE_SEMI_SQUAT → POSE_STAND
  DONE,         // hold POSE_STAND indefinitely
};

static const char* phase_name(Phase p) {
  switch (p) {
    case Phase::INIT:        return "INIT";
    case Phase::GAIN_RAMP:   return "GAIN_RAMP";
    case Phase::STAND_UP:    return "STAND_UP";
    case Phase::HOLD_STAND:  return "HOLD_STAND";
    case Phase::SQUAT:       return "SQUAT";
    case Phase::HOLD_SQUAT:  return "HOLD_SQUAT";
    case Phase::STAND_AGAIN: return "STAND_AGAIN";
    case Phase::DONE:        return "DONE";
    default:                 return "?";
  }
}

// Duration of each phase (seconds)
static double phase_duration(Phase p) {
  switch (p) {
    case Phase::GAIN_RAMP:   return 2.0;
    case Phase::STAND_UP:    return 3.0;
    case Phase::HOLD_STAND:  return 2.0;
    case Phase::SQUAT:       return 3.0;
    case Phase::HOLD_SQUAT:  return 2.0;
    case Phase::STAND_AGAIN: return 3.0;
    default:                 return 1e9;  // INIT / DONE run indefinitely
  }
}

static Phase next_phase(Phase p) {
  switch (p) {
    case Phase::INIT:        return Phase::GAIN_RAMP;
    case Phase::GAIN_RAMP:   return Phase::STAND_UP;
    case Phase::STAND_UP:    return Phase::HOLD_STAND;
    case Phase::HOLD_STAND:  return Phase::SQUAT;
    case Phase::SQUAT:       return Phase::HOLD_SQUAT;
    case Phase::HOLD_SQUAT:  return Phase::STAND_AGAIN;
    case Phase::STAND_AGAIN: return Phase::DONE;
    default:                 return Phase::DONE;
  }
}

// ── Math helpers ─────────────────────────────────────────────────────────────

static float smoothstep(double t) {
  t = std::clamp(t, 0.0, 1.0);
  return static_cast<float>(t * t * (3.0 - 2.0 * t));
}

static float lerp(float a, float b, float t) { return a + (b - a) * t; }

// ── Node ─────────────────────────────────────────────────────────────────────

class H2StandSquatExample : public rclcpp::Node {
 public:
  H2StandSquatExample()
      : Node("h2_stand_squat_example"),
        mode_machine_(0),
        loco_client_(this) {
    lowstate_sub_ = create_subscription<topstar_hg::msg::LowState>(
        HG_STATE_TOPIC, rclcpp::SensorDataQoS(),
        [this](topstar_hg::msg::LowState::SharedPtr msg) { OnLowState(msg); });

    lowcmd_pub_ = create_publisher<topstar_hg::msg::LowCmd>(HG_CMD_TOPIC, 10);

    control_timer_ = create_wall_timer(
        std::chrono::milliseconds(2), [this] { Control(); });
    publish_timer_ = create_wall_timer(
        std::chrono::milliseconds(2), [this] { WriteLowCommand(); });

    manual_thread_ = std::thread([this] { EnsureManualMode(); });

    RCLCPP_INFO(get_logger(),
                "H2StandSquatExample ready. Sequence: GAIN_RAMP(2s) → "
                "STAND_UP(3s) → HOLD(2s) → SEMI_SQUAT(3s) → HOLD(2s) → "
                "STAND_AGAIN(3s) → DONE");
  }

  ~H2StandSquatExample() override {
    stop_manual_thread_ = true;
    if (manual_thread_.joinable()) manual_thread_.join();
  }

 private:
  // ── Manual-mode acquisition thread ────────────────────────────────────────

  void EnsureManualMode() {
    while (rclcpp::ok() && !stop_manual_thread_ && !manual_mode_ready_) {
      int current_fsm = -1;
      if (loco_client_.GetFsmId(current_fsm) == 0 && current_fsm == 9) {
        manual_mode_ready_ = true;
        RCLCPP_INFO(get_logger(), "Robot already in FSM_MANUAL (fsm_id=9)");
        return;
      }

      const int32_t ret = loco_client_.Manual();
      if (ret == 0) {
        manual_mode_ready_ = true;
        RCLCPP_INFO(get_logger(), "Switched to FSM_MANUAL (fsm_id=9)");
        return;
      }

      RCLCPP_WARN(get_logger(),
                  "Waiting for /api/sport to accept FSM_MANUAL (ret=%d)", ret);
      for (int i = 0; i < 5 && rclcpp::ok() && !stop_manual_thread_; ++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }

  // ── LowState subscriber ───────────────────────────────────────────────────

  void OnLowState(topstar_hg::msg::LowState::SharedPtr msg) {
    // Motor fault detection (mirrors h2_joint_oscillation_example.cpp)
    const bool sys_fault = (msg->reserve[0] & 0xFFU) != 0U;
    int per_motor_fault_id = -1;
    for (int i = 0; i < H2_NUM_MOTOR; ++i) {
      if (msg->motor_state[i].motorstate != 0U) { per_motor_fault_id = i; break; }
    }

    if (sys_fault || per_motor_fault_id >= 0) {
      if (!motor_fault_active_.exchange(true)) {
        const int fid = sys_fault
            ? static_cast<int>((msg->reserve[0] >> 8) & 0xFFU)
            : per_motor_fault_id;
        RCLCPP_ERROR(get_logger(),
                     "[FAULT] Motor %d fault — halting lowcmd output", fid);
      }
    } else {
      if (motor_fault_active_.exchange(false))
        RCLCPP_WARN(get_logger(), "[FAULT] Motor fault cleared");
    }

    MotorState state;
    for (int i = 0; i < H2_NUM_MOTOR; ++i) {
      state.q[i]  = msg->motor_state[i].q;
      state.dq[i] = msg->motor_state[i].dq;
    }
    state_buf_.SetData(state);
    mode_machine_.store(msg->mode_machine);
  }

  // ── Control (500 Hz) ──────────────────────────────────────────────────────

  void Control() {
    if (!manual_mode_ready_ || motor_fault_active_) return;

    auto state = state_buf_.GetData();
    if (!state) return;

    // Capture initial pose once when entering GAIN_RAMP
    if (phase_ == Phase::INIT) {
      EnterPhase(Phase::GAIN_RAMP, *state);
      return;
    }

    // Advance elapsed time
    phase_elapsed_ += control_dt_;

    // Phase transition
    if (phase_ != Phase::DONE && phase_elapsed_ >= phase_duration(phase_)) {
      EnterPhase(next_phase(phase_), *state);
    }

    // Gain ramp ratio (shared across all motion phases)
    const float gain_t = smoothstep(total_elapsed_ / gain_ramp_duration_);
    total_elapsed_ += control_dt_;

    MotorCommand cmd;
    BuildLegCommand(*state, cmd, gain_t);
    BuildUpperBodyCommand(cmd, gain_t);
    cmd_buf_.SetData(cmd);
  }

  void EnterPhase(Phase next, const MotorState& state) {
    // Snapshot the leg joints at phase entry so each lerp starts from the
    // actual position at that moment (robust to external disturbances).
    for (int i = 0; i < 12; ++i)
      phase_start_pose_[i] = state.q[LEG_JOINTS[i]];

    phase_elapsed_ = 0.0;
    if (phase_ != next) {
      RCLCPP_INFO(get_logger(), "Phase: %s → %s",
                  phase_name(phase_), phase_name(next));
      phase_ = next;
    }
  }

  void BuildLegCommand(const MotorState& /*state*/, MotorCommand& cmd,
                       float gain_t) {
    const float t = smoothstep(phase_elapsed_ / phase_duration(phase_));

    for (int i = 0; i < 12; ++i) {
      const int  jid   = LEG_JOINTS[i];
      JointGains gains = leg_gains(jid);
      float target     = phase_start_pose_[i];  // default: hold

      switch (phase_) {
        case Phase::GAIN_RAMP:
          // Hold captured pose, ramp gains only
          target = phase_start_pose_[i];
          break;

        case Phase::STAND_UP:
          target = lerp(phase_start_pose_[i], POSE_STAND[i], t);
          break;

        case Phase::HOLD_STAND:
        case Phase::DONE:
          target = POSE_STAND[i];
          break;

        case Phase::SQUAT:
          target = lerp(POSE_STAND[i], POSE_SEMI_SQUAT[i], t);
          break;

        case Phase::HOLD_SQUAT:
          target = POSE_SEMI_SQUAT[i];
          break;

        case Phase::STAND_AGAIN:
          target = lerp(POSE_SEMI_SQUAT[i], POSE_STAND[i], t);
          break;

        default:
          break;
      }

      cmd.q_target[jid] = target;
      cmd.kp[jid]       = gain_t * gains.kp;
      cmd.kd[jid]       = gain_t * gains.kd;
    }
  }

  void BuildUpperBodyCommand(MotorCommand& cmd, float gain_t) {
    for (const auto& j : UPPER_BODY) {
      cmd.q_target[j.index] = 0.0f;
      cmd.kp[j.index]       = gain_t * j.kp;
      cmd.kd[j.index]       = gain_t * j.kd;
    }
  }

  // ── Publish (500 Hz) ─────────────────────────────────────────────────────

  void WriteLowCommand() {
    if (!manual_mode_ready_ || motor_fault_active_) return;

    auto cmd = cmd_buf_.GetData();
    if (!cmd) return;

    topstar_hg::msg::LowCmd msg;
    msg.mode_pr      = 0;  // PR mode
    msg.mode_machine = mode_machine_.load();

    for (int i = 0; i < H2_NUM_MOTOR; ++i) {
      msg.motor_cmd[i].mode = 1;
      msg.motor_cmd[i].q    = cmd->q_target[i];
      msg.motor_cmd[i].dq   = 0.0f;
      msg.motor_cmd[i].tau  = 0.0f;
      msg.motor_cmd[i].kp   = cmd->kp[i];
      msg.motor_cmd[i].kd   = cmd->kd[i];
    }

    get_crc(msg);
    lowcmd_pub_->publish(msg);

    // Periodic phase/progress log (~1 Hz at 500 Hz publish rate)
    if (++log_counter_ % 500 == 0) {
      log_counter_ = 0;
      RCLCPP_INFO(get_logger(), "[%s] elapsed=%.2f s / %.2f s",
                  phase_name(phase_), phase_elapsed_,
                  phase_duration(phase_));
    }
  }

  // ── Members ───────────────────────────────────────────────────────────────

  rclcpp::Subscription<topstar_hg::msg::LowState>::SharedPtr lowstate_sub_;
  rclcpp::Publisher<topstar_hg::msg::LowCmd>::SharedPtr      lowcmd_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  std::thread manual_thread_;

  // loco_client_ must come after Node construction; mode_machine_ before it
  // so the initializer list order matches declaration order.
  std::atomic<uint8_t> mode_machine_{0};
  topstar::robot::h2::LocoClient loco_client_;

  DataBuffer<MotorState>   state_buf_;
  DataBuffer<MotorCommand> cmd_buf_;
  std::atomic<bool>    manual_mode_ready_{false};
  std::atomic<bool>    stop_manual_thread_{false};
  std::atomic<bool>    motor_fault_active_{false};

  Phase  phase_{Phase::INIT};
  double phase_elapsed_{0.0};
  double total_elapsed_{0.0};   // for global gain ramp
  int    log_counter_{0};

  // Leg joint positions at the start of the current phase
  std::array<float, 12> phase_start_pose_{};

  static constexpr double control_dt_        = 0.002;
  static constexpr double gain_ramp_duration_ = 2.0;  // matches GAIN_RAMP phase
};

// ── main ─────────────────────────────────────────────────────────────────────

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<H2StandSquatExample>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

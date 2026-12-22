/**
 * @file JointConfig.h
 * @brief Joint configuration structures and default parameters
 * 
 * This file defines the complete configuration structure for multi-DOF joints.
 * Each joint can have:
 * - Multiple degrees of freedom (DOF) - up to MAX_DOFS
 * - Multiple motors - up to MAX_MOTORS
 * 
 * STRUCTURE HIERARCHY:
 * JointConfig (top level)
 *   ├─ DofConfig[MAX_DOFS]
 *   │   ├─ MotionParams (speed, acceleration, path planning)
 *   │   ├─ AngleLimits (min/max joint angles)
 *   │   └─ ZeroMappingParams (calibration parameters)
 *   └─ MotorConfig[MAX_MOTORS]
 *       └─ MotorPIDParams (motor control gains with filtering)
 * 
 * DEFAULT VALUES:
 * - Inner loop PID: Used for motor torque control
 * - Outer loop PID: Used for position control cascade
 * - All defaults are conservative and should be tuned per joint type
 */

#ifndef JOINT_CONFIG_H
#define JOINT_CONFIG_H

#include <Arduino.h>

// ============================================================================
// DEFAULT PID PARAMETERS
// ============================================================================

// Default inner loop PID values (motor torque control)
// These control the motor's torque output directly
constexpr float PID_DEFAULT_INNER_KP = 10.0f;
constexpr float PID_DEFAULT_INNER_KI = 1.0f;
constexpr float PID_DEFAULT_INNER_KD = 0.25f;
// Safety floor for antagonistic tendon DOFs. Bench data on 2026-06-30 showed
// inner Kd=0 can remove enough motor-loop damping to cause a physical runaway
// before higher-level mapping limits intervene.
constexpr float PID_MIN_TENDON_INNER_KD = 0.20f;

// Default outer loop PID values (position control)
// These control the joint position using the cascade architecture
// Tuned 2026-01-10: Kp reduced for smoother response, Kd for damping
constexpr float PID_DEFAULT_OUTER_KP = 8.0f;
constexpr float PID_DEFAULT_OUTER_KI = 8.0f;
constexpr float PID_DEFAULT_OUTER_KD = 0.08f;

// Default tendon control parameters
// STIFFNESS: Separates motor references to keep both tendons in tension
// Higher values = more co-contraction = less vibration but more energy consumption
// Increase if you see vibrations from slack tendons (especially under gravitational load)
// Tuned 2024-12-29: Increased for better stability under load
constexpr float PID_DEFAULT_STIFFNESS_DEG = 25.0f;  // Tendon pretension reference (degrees)
constexpr float PID_DEFAULT_CASCADE       = 1.0f;  // Cascade influence factor (0.0-1.0)

// ============================================================================
// SYSTEM LIMITS
// ============================================================================

// Note: MAX_MOTORS and MAX_DOFS are also defined in global.h
// These local definitions ensure this header is self-contained
#ifndef MAX_MOTORS
#define MAX_MOTORS 6       // Maximum motors per joint (hip has 6)
#endif

#ifndef MAX_DOFS
#define MAX_DOFS 3         // Maximum DOFs per joint (hip has 3)
#endif

#define DEFAULT_JOINT_ID 0 // Default joint ID when not specified

// ============================================================================
// CONFIGURATION STRUCTURES
// ============================================================================

/**
 * @brief Motor PID parameters with filtering (4-term)
 * 
 * Extended PID parameters for motor control including low-pass filtering.
 * This extends the basic PIDGains structure (from common_types.h) with
 * an additional tau parameter for derivative filtering.
 * 
 * Used in: Motor inner control loop for torque output
 */
struct MotorPIDParams {
  float kp;  // Proportional gain
  float ki;  // Integral gain
  float kd;  // Derivative gain
  float tau; // Low-pass filter time constant for derivative term (seconds)
};

/**
 * @brief Motor configuration for a single motor
 * 
 * Motors can belong to:
 * - antagonistic tendon pairs (agonist/antagonist)
 * - direct-drive single-motor DOFs
 */
enum DriveType : uint8_t {
  DRIVE_ANTAGONISTIC_TENDON = 0,
  DRIVE_DIRECT_DRIVE = 1,
};

enum MotorRole : uint8_t {
  MOTOR_ROLE_AGONIST = 0,
  MOTOR_ROLE_ANTAGONIST = 1,
  MOTOR_ROLE_DIRECT = 2,
};

struct MotorConfig {
  uint8_t id;           // Motor CAN ID for communication
  uint8_t dof_index;    // Which DOF this motor contributes to (0, 1, or 2)
  char name[16];        // Human-readable name (e.g., "extensor", "flexor")
  bool invert;          // Direction inversion flag
  bool is_agonist;      // true = agonist (primary), false = antagonist
  MotorRole role;       // Explicit role (supports direct-drive single motor)
  float max_torque;     // Torque limit in motor-driver counts (command range -2048 to 2048), not mNm or N*m
  float reduction_gear; // Gear reduction ratio (e.g., 10.0 means 10:1)
  MotorPIDParams pid;   // Inner loop PID gains for this motor
};

/**
 * @brief DOF motion parameters for trajectory planning
 * 
 * Controls how the joint moves between positions.
 */
struct MotionParams {
  int path_steps;                         // Number of steps for path discretization
  float max_speed;                        // Maximum angular velocity (rad/s)
  float accel_time;                       // Acceleration ramp time (seconds)
  int sampling_period;                    // Control loop sampling period (microseconds)
  float holding_position_error_threshold; // Error threshold (degrees) - motors stop if exceeded
};

/**
 * @brief DOF angle limits for safety
 * 
 * Defines the safe operating range for the joint.
 * - min/max_angle: Physical/mechanical limits (absolute boundaries)
 * - operating_min/max: Desired operational range (command targets allowed here)
 *   When operating_* are 0, they default to physical limits
 */
struct AngleLimits {
  float min_angle;      // Minimum physical/mechanical angle (degrees)
  float max_angle;      // Maximum physical/mechanical angle (degrees)
  float operating_min;  // Minimum operational angle (degrees), 0 = use min_angle
  float operating_max;  // Maximum operational angle (degrees), 0 = use max_angle
};

/**
 * @brief Zero-finding and calibration parameters
 * 
 * Parameters for the automatic calibration procedure that maps
 * motor angles to joint angles. This process establishes the
 * relationship between tendon lengths and joint positions.
 */
struct ZeroMappingParams {
  // Offset recalculation parameters
  int recalc_offset_torque;             // Torque for recalculating zero offsets (driver counts)
  int recalc_offset_duration;           // Duration for offset recalculation (milliseconds)
  float zero_angle_offset;              // Angle offset to apply after finding zero (degrees)
  
  // Pretensioning parameters
  float pretension_torque;              // Initial pretension torque (driver counts)
  int pretension_timeout;               // Timeout for pretensioning phase (milliseconds)
  
  // Auto-mapping parameters
  float tensioning_torque;              // Constant tension during mapping (driver counts)
  float auto_mapping_step;              // Angular step size for mapping (degrees)
  int auto_mapping_settle_time;         // Settling time between steps (milliseconds)
  float auto_mapping_speed;             // Motor speed during mapping (degrees/s)
  float auto_mapping_resistance_torque; // Resistance torque threshold for mapping (driver counts)
  float position_threshold;             // Position convergence threshold (degrees)
  
  // Safe mapping range (more conservative than absolute limits)
  float auto_mapping_min_angle;         // Minimum angle for auto-mapping (degrees)
  float auto_mapping_max_angle;         // Maximum angle for auto-mapping (degrees)
  bool auto_mapping_invert_direction;   // NEW: Invert logic for motor movement during mapping
};

struct DofCapabilityFlags {
  bool supports_pretension;
  bool supports_recalc_offset;
  bool supports_auto_mapping;
  bool supports_outer_impedance;
  bool supports_slack_diag;
  bool supports_retension_probe;
};

constexpr DofCapabilityFlags DOF_CAP_TENDON = {
    .supports_pretension = true,
    .supports_recalc_offset = true,
    .supports_auto_mapping = true,
    .supports_outer_impedance = true,
    .supports_slack_diag = true,
    .supports_retension_probe = true,
};

constexpr DofCapabilityFlags DOF_CAP_DIRECT_DRIVE = {
    .supports_pretension = false,
    .supports_recalc_offset = false,
    .supports_auto_mapping = false,
    .supports_outer_impedance = true,
    .supports_slack_diag = false,
    .supports_retension_probe = false,
};

/**
 * @brief Complete configuration for a single degree of freedom
 * 
 * Combines all parameters needed to control one DOF:
 * motion planning, safety limits, and calibration settings.
 */
struct DofConfig {
  char name[32];                  // Human-readable DOF name (e.g., "flexion_extension")
  uint8_t encoder_channel;        // Encoder channel index for this DOF
  bool encoder_invert;            // true = invert encoder readings
  DriveType drive_type;           // Tendon pair vs direct-drive single motor
  uint8_t motor_count;            // Number of motors assigned to this DOF
  DofCapabilityFlags capabilities; // Feature support for host/firmware branching
  MotionParams motion;            // Motion and trajectory parameters
  AngleLimits limits;             // Safety angle limits
  ZeroMappingParams zero_mapping; // Calibration and zero-finding parameters
};

/**
 * @brief Complete configuration for an entire joint
 * 
 * Top-level structure containing all DOFs and motors for a joint.
 * This is the structure used in config_presets.h to define each joint type.
 * 
 * IMPORTANT: Arrays are sized to MAX_DOFS and MAX_MOTORS, but only
 * the first dof_count and motor_count elements are valid.
 */
struct JointConfig {
  char name[32];                  // Joint name (e.g., "knee_left", "hip_right")
  uint8_t joint_id;               // Unique joint identifier (see config_presets.h)
  uint8_t dof_count;              // Number of active DOFs (1-3)
  uint8_t motor_count;            // Number of active motors (2-6)
  DofConfig dofs[MAX_DOFS];       // Array of DOF configurations
  MotorConfig motors[MAX_MOTORS]; // Array of motor configurations
};

#endif // JOINT_CONFIG_H

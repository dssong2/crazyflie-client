#include "controller_ae483.h"
#include "stabilizer_types.h"
#include "power_distribution.h"
#include "log.h"
#include "param.h"
#include "num.h"
#include "math3d.h"

// Sensor measurements
// - tof (from the z ranger on the flow deck)
static uint16_t tof_count = 0;
static float tof_distance = 0.0f;
// - flow (from the optical flow sensor on the flow deck)
static uint16_t flow_count = 0;
static float flow_dpixelx = 0.0f;
static float flow_dpixely = 0.0f;

// Parameters
static bool use_observer = false;
static bool reset_observer = false;
static bool gains_are_set = false;
static bool control_started = false;
static bool flown_once = false;          // _nikita: controller has run since the last observer reset
static float restart_psi_max = 15.0f;   // _nikita: heading limit (deg) for a restart after a touchdown
// _nikita ground tilt (ae483nik group): with the drone on the floor, run ONLY
// the two rear motors (m2, m3; m1 and m4 off) so the rear lifts and the drone
// rests nose-down at gt_angle on the box's front edge. The rear pair can give at
// most ~0.69 of the weight, so the drone cannot fly or slide off the way the
// first version did (all four motors at 0.9 hover + pitch torque took off).
// Resting on the floor, the BBs feel real gravity along the tilted box floor and
// roll out the front. Rear thrust R is a fraction of the hover weight eq_f_z:
//   phase 1 (ramp): R = gt_r0 + gt_ramp t until the rear lifts (theta > gt_lift);
//                   that R balances the weight about the front edge
//   phase 2 (hold): R = balance + gt_kp (angle error) - gt_kd w_y for gt_hold s
//   phase 3 (lower): same law, target ramps from gt_angle down to -2 deg over
//                   gt_lower s; ends once theta < gt_flat (rear back on the
//                   floor, touching down at ~1 deg/s), so the takeoff starts flat
// Simulated with the front edge 2-6 cm ahead of the CG: lift within 1.1 s,
// peak <= 6.4 deg for 5, held within 1.5 deg. If the rear has not lifted by
// gt_tmax, it ends. Past gt_max all motors stop (the drone falls back flat)
// until the client stops sending setpoints.
static uint16_t gt_trigger = 0;
static uint16_t gt_trigger_seen = 0;
static float gt_angle = 5.0f;           // deg nose-down
static float gt_r0 = 0.35f;             // rear thrust at the start, fraction of hover weight
static float gt_ramp = 0.3f;            // per s, rear thrust ramp in phase 1
static float gt_lift = 0.3f;            // deg: the rear has lifted
static float gt_lag = 0.056f;           // s, motor lag: the thrust still on its way when the rear lifts
static float gt_kp = 1.6f;              // fraction of hover weight per rad
static float gt_kd = 0.7f;              // fraction of hover weight per rad/s
static float gt_hold = 0.7f;            // s at the angle
static float gt_lower = 0.5f;           // s to ramp the target back down
static float gt_flat = 1.0f;            // deg: back on the floor
static float gt_tmax = 4.0f;            // s, longest ground tilt in all
static float gt_max = 20.0f;            // deg: motors off past this
static uint8_t gt_phase = 0;            // logged: 0 off, 1 ramp, 2 hold, 3 lower
static uint16_t gt_lower_steps = 0;
static bool gt_killed = false;          // logged
static uint16_t gt_steps = 0;           // steps since the trigger
static uint16_t gt_hold_steps = 0;
static float gt_base = 0.0f;            // rear thrust, fraction of hover weight
static float gt_rear = 0.0f;            // commanded rear thrust this step

// State
static float p_x = 0.0f;
static float p_y = 0.0f;
static float p_z = 0.0f;
static float psi = 0.0f;
static float theta = 0.0f;
static float phi = 0.0f;
static float v_x = 0.0f;
static float v_y = 0.0f;
static float v_z = 0.0f;
static float w_x = 0.0f;
static float w_y = 0.0f;
static float w_z = 0.0f;

// Input
static float tau_x = 0.0f;
static float tau_y = 0.0f;
static float tau_z = 0.0f;
static float f_z = 0.0f;

// Desired position
static float p_x_des = 0.0f;
static float p_y_des = 0.0f;
static float p_z_des = 0.0f;

// Desired velocity (feed-forward). Plain position setpoints arrive with zero
// velocity (the commander zeroes every setpoint before decoding), so this only
// matters when the client sends full-state setpoints (move_smooth with
// velocity_feedforward = True).
static float v_x_des = 0.0f;
static float v_y_des = 0.0f;
static float v_z_des = 0.0f;

// Motor power command
static uint16_t m_1 = 0;
static uint16_t m_2 = 0;
static uint16_t m_3 = 0;
static uint16_t m_4 = 0;
// Measurements
static float n_x = 0.0f;
static float n_y = 0.0f;
static float r = 0.0f;
static float a_z = 0.0f;

// Constants
static float g = 9.81f;

// Observer gains from project/observer_design.ipynb (observer_gains.json,
// created 2026-11-09T11:34:48). Mocap observer: all 9 states corrected.
// Rows: p_x, p_y, p_z, psi, theta, phi, v_x, v_y, v_z
// Columns: errors in p_x, p_y, p_z, psi, theta, phi (estimate - mocap)
static const float L[9][6] = {
  {25.89153514f, 0.0f, 0.0f, 0.0f, 0.01161849242f, 0.0f},
  {0.0f, 34.51561754f, 0.0f, 0.0f, 0.0f, -0.02295224165f},
  {0.0f, 0.0f, 8.635718892f, 0.0f, 0.0f, 0.0f},
  {0.0f, 0.0f, 0.0f, 0.3446612598f, 0.0f, 0.0f},
  {6.571609982f, 0.0f, 0.0f, 0.0f, 0.1187164954f, 0.0f},
  {0.0f, -12.23070354f, 0.0f, 0.0f, 0.0f, 0.3750773607f},
  {97.14967006f, 0.0f, 0.0f, 0.0f, 0.3021999114f, 0.0f},
  {0.0f, 147.2248173f, 0.0f, 0.0f, 0.0f, -0.8008196608f},
  {0.0f, 0.0f, 27.37478053f, 0.0f, 0.0f, 0.0f}
};

// Mocap pose as received (marker deck, in the mocap frame). Written by
// ae483UpdateWithPose, which runs in the estimator task each time flight.py
// forwards a pose with drone_client.send_pose. The controller copies it out
// when mocap_new is set.
static volatile bool mocap_new = false;
static uint16_t mocap_count = 0;
static float pose_x = 0.0f;
static float pose_y = 0.0f;
static float pose_z = 0.0f;
static float pose_qx = 0.0f;
static float pose_qy = 0.0f;
static float pose_qz = 0.0f;
static float pose_qw = 1.0f;

// Mocap measurements in the start frame (origin on the ground below where the
// drone sat at the first pose after an observer reset, x axis along its
// initial heading). Same frame as the offline replay in observer_design.ipynb.
static float p_x_meas = 0.0f;
static float p_y_meas = 0.0f;
static float p_z_meas = 0.0f;
static float psi_meas = 0.0f;
static float theta_meas = 0.0f;
static float phi_meas = 0.0f;

// Start frame, set from the first pose after an observer reset
static bool mocap_origin_set = false;
static float mocap_x0 = 0.0f;
static float mocap_y0 = 0.0f;
static float mocap_z0 = 0.0f;
static float mocap_psi0 = 0.0f;

// Marker deck geometry (same values as transform_data_mocap in mytools.py)
static float d_1 = 0.016f;  // marker deck center above the body frame origin (m)
static float d_2 = 0.009f;  // body frame origin above the ground when sitting (m)

// Mocap older than this many 500 Hz steps (0.2 s) is not used for correction
static uint16_t mocap_age = 0;
static const uint16_t mocap_stale_steps = 100;

// Gains (these are set by flight.py - do not edit the values here)
static float eq_tau_x_cmd = 0.0f;
static float k_tau_x_cmd_p_y = 0.0f;
static float k_tau_x_cmd_phi = 0.0f;
static float k_tau_x_cmd_v_y = 0.0f;
static float k_tau_x_cmd_w_x = 0.0f;
static float k_tau_x_cmd_tau_x = 0.0f;
static float k_tau_x_cmd_e_y = 0.0f;
static float eq_tau_y_cmd = 0.0f;
static float k_tau_y_cmd_p_x = 0.0f;
static float k_tau_y_cmd_theta = 0.0f;
static float k_tau_y_cmd_v_x = 0.0f;
static float k_tau_y_cmd_w_y = 0.0f;
static float k_tau_y_cmd_tau_y = 0.0f;
static float k_tau_y_cmd_e_x = 0.0f;
static float eq_tau_z = 0.0f;
static float k_tau_z_psi = 0.0f;
static float k_tau_z_w_z = 0.0f;
static float eq_f_z = 0.0f;
static float k_f_z_p_z = 0.0f;
static float k_f_z_v_z = 0.0f;
static float k_f_z_e_z = 0.0f;
// For time delay
static float tau_x_cmd = 0.0f;    // tau_x command
static float tau_y_cmd = 0.0f;    // tau_y command
static float w_x_old = 0.0f;      // value of w_x from previous time step
static float w_y_old = 0.0f;      // value of w_y from previous time step
// Box v1 values. Box v2 measured J_x = 1.603e-5, J_y = 1.724e-5
// (3_mass_and_inertia/runs/box_v2); these were left at box v1 so this file
// matches the firmware that flew. The ~15% mismatch only affects the torque
// estimate tau_x/tau_y.
static float J_x = 1.846e-05;     // principal moment of inertia about x_B axis (box v1, project-MOI)
static float J_y = 1.899e-05;     // principal moment of inertia about y_B axis (box v1, project-MOI)
static float dt = 0.002f;         // time step (corresponds to 500 Hz)
// For integral action
static float e_x = 0.0f;    // integrated error in p_x
static float e_y = 0.0f;    // integrated error in p_y
static float e_z = 0.0f;    // integrated error in p_z

// Payload release maneuver (Milestone 3): a short thrust cut with a sharp tilt,
// then brake the sideways speed and hand back to the LQR controller. The client
// starts one by incrementing rel_trigger (ae483rel group); the rest are settings.
//   phase 1 (cut):     f_z = rel_cut_frac * eq_f_z for rel_t_cut, tilting toward rel_angle
//   phase 2 (tilt):    keep tilting until within rel_ang_tol of rel_angle, or the
//                      drone stops rotating toward it, or rel_t_tilt runs out
//   phase 3 (brake):   PD tracks a small braking tilt, rel_k_brake * (sideways
//                      speed), at most rel_brake_max, until level and slower than
//                      rel_v_done (at least rel_t_level, at most rel_t_level_max)
//   phase 4 (recover): LQR with the position error limited to rel_p_err_max,
//                      for rel_t_recover, then normal LQR
//   phase 5 (wind-up, _nikita): only when rel_windup_angle > 0, and before
//                      phase 1. PD tilts the drone the OTHER way from
//                      rel_angle (backward for a forward tilt) until within
//                      rel_windup_tol of rel_windup_angle or rel_t_windup runs
//                      out, then goes straight to phase 1 while it is still
//                      swinging back. The forward tilt then has to reverse
//                      that swing and cover the extra angle, so its starting
//                      angular acceleration (the push that slides the cubes
//                      out) is larger and the PD cannot ease into it.
//                      rel_windup_angle = 0 gives the original maneuver.
// rel_axis 0 = roll (phi; positive tips the drone toward -y, i.e. to its
// right), 1 = pitch (theta; positive tips it toward +x). Through phases 1-4,
// torque gets motor headroom before thrust, but thrust never goes below
// rel_fz_min_frac of hover. Position integrators are frozen throughout.
//
// Flight history (full box):
//   run 1: tilt stopped at 23 deg (t_tilt 0.15), no trim while levelling ->
//          30 cm drift, then the LQR handoff saturated the motors.
//   run 2: tilt reached -28.7 deg but never counted as done (needed exactly
//          -30), so it stayed tilted 0.4 s and built ~1 m/s. Levelling with
//          the full LQR asked for so much torque that the allocation halved
//          thrust (f_z pinned at 0.228 N); it rolled to +77 deg and crashed.
static uint16_t rel_trigger = 0;       // client increments this to start a release
static uint16_t rel_trigger_seen = 0;
static uint8_t rel_axis = 0;
static float rel_angle = -30.0f;       // tilt target (deg, signed); -30 roll tips to the drone's left (+y), the box opening
static float rel_ang_tol = 3.0f;       // tilt counts as reached within this (deg)
static float rel_t_cut = 0.075f;       // thrust cut duration (s)
static float rel_cut_frac = 1.0f;      // thrust during the cut, as a fraction of eq_f_z (1 = no cut)
static float rel_t_tilt = 0.3f;        // longest time to keep tilting after the cut (s)
static float rel_k_brake = 0.34f;      // braking tilt per sideways speed (rad per m/s): 1 / (g * 0.3 s)
static float rel_brake_max = 15.0f;    // largest braking tilt (deg)
static float rel_v_done = 0.15f;       // braking is done below this sideways speed (m/s)
static float rel_t_level = 0.1f;       // least time braking (s)
static float rel_t_level_max = 2.0f;   // most time braking (s)
static float rel_t_recover = 1.0f;     // limited-error LQR before normal control (s)
static float rel_p_err_max = 0.1f;     // position error the LQR sees while recovering (m)
static float rel_fz_min_frac = 0.7f;   // thrust floor during the maneuver, fraction of eq_f_z
static float rel_kill_angle = 75.0f;   // motors off beyond this tilt during the maneuver (deg)
// PD gains: wn = 15 rad/s, zeta = 1 with J = 1.846e-5. Faster is unstable with
// the 56 ms motor lag (wn = 20, zeta = 0.7 already drops over 1 m in simulation).
static float rel_k_ang = 0.00415f;     // PD on angle (N m / rad): J * 15^2
static float rel_k_w = 0.000554f;      // PD on rate (N m s / rad): 2 * 1.0 * 15 * J
static float rel_max_angle = 50.0f;    // abort to levelling beyond this (deg)
static float rel_windup_angle = 0.0f;  // _nikita: back-tilt before the tilt (deg, magnitude, opposite rel_angle; 0 = off)
static float rel_windup_tol = 2.0f;    // _nikita: wind-up counts as reached within this (deg)
static float rel_t_windup = 0.25f;     // _nikita: longest wind-up (s)
static uint8_t rel_phase = 0;
static bool rel_killed = false;        // set by the kill angle; cleared when setpoints stop (logged)
static float rel_trim_x = 0.0f;        // LQR roll torque, 0.5 s average before the release (logged)
static float rel_trim_y = 0.0f;        // LQR pitch torque, same
static uint16_t rel_steps = 0;         // 500 Hz steps in the current phase
static uint16_t rel_count = 0;         // releases started (logged)
static float rel_target = 0.0f;        // current attitude target on rel_axis (rad, logged)

// _nikita yaw shake (ae483yaw group): swing the heading clockwise to -yaw_amp,
// then counterclockwise to +yaw_amp, and so on for yaw_n swings, then steer
// back to psi = 0 and hand back to the LQR. The client starts one by
// incrementing yaw_trigger. Each swing uses bang-bang yaw torque: yaw_frac of
// whatever motor room is left after thrust, roll and pitch (computed every
// step, per direction, so yaw never clips a motor and never costs thrust).
// A swing ends when the predicted stopping angle (motor lag + the reverse
// torque available) reaches yaw_amp, so the next swing's torque stops it there.
// The LQR and the observer assume psi near 0 (body x = world x), so keep
// yaw_amp to about 45 deg or less; yaw_max_psi forces the return beyond it.
// yaw_phase (logged): 0 off, 1..yaw_n swing number, 255 returning to 0.
static uint16_t yaw_trigger = 0;
static uint16_t yaw_trigger_seen = 0;
static float yaw_amp = 30.0f;          // deg, swing amplitude about psi = 0
static uint8_t yaw_n = 2;              // swings: 1 = cw only, 2 = cw then ccw, ...
static float yaw_frac = 0.8f;          // fraction of the free motor room used for yaw torque
static float yaw_J_z = 2.65e-5f;       // kg m^2 (box v2, project-MOI/runs/box_v2)
static float yaw_lag = 0.056f;         // s, motor lag used to predict the stop
static float yaw_t_swing = 0.6f;       // s, longest swing
static float yaw_wn = 6.0f;            // rad/s, return PD (zeta = 1)
static float yaw_t_return = 1.5f;      // s, longest return before the LQR takes over
static float yaw_max_psi = 70.0f;      // deg, return at once beyond this
static uint8_t yaw_phase = 0;
static uint16_t yaw_steps = 0;
static uint16_t yaw_count = 0;         // shakes started (logged)
static float yaw_tau_last = 0.0f;      // yaw torque commanded on the previous step (N m)
static float yaw_trim = 0.0f;          // LQR yaw torque, 0.5 s average before the shake (N m)
static float yaw_drop = 0.0f;          // thrust that may be traded for yaw torque, fraction (0 = none)
static float yaw_stop_gain = 1.0f;     // scales the predicted stopping angle (lower = swing longer)

void ae483UpdateWithTOF(tofMeasurement_t *tof)
{
  tof_distance = tof->distance;
  tof_count++;
}

void ae483UpdateWithFlow(flowMeasurement_t *flow)
{
  flow_dpixelx = flow->dpixelx;
  flow_dpixely = flow->dpixely;
  flow_count++;
}

void ae483UpdateWithDistance(distanceMeasurement_t *meas)
{
  // If you have a loco positioning deck, this function will be called
  // each time a distance measurement is available. You will have to write
  // code to handle these measurements. These data are available:
  //
  //  meas->anchorId  uint8_t   id of anchor with respect to which distance was measured
  //  meas->x         float     x position of this anchor
  //  meas->y         float     y position of this anchor
  //  meas->z         float     z position of this anchor
  //  meas->distance  float     the measured distance
}

void ae483UpdateWithPosition(positionMeasurement_t *meas)
{
  // This function will be called each time you send an external position
  // measurement (x, y, z) from the client, e.g., from a motion capture system.
  // You will have to write code to handle these measurements. These data are
  // available:
  //
  //  meas->x         float     x component of external position measurement
  //  meas->y         float     y component of external position measurement
  //  meas->z         float     z component of external position measurement
}

void ae483UpdateWithPose(poseMeasurement_t *meas)
{
  // Called each time a mocap pose arrives (position x, y, z and orientation as
  // a quaternion, of the marker deck, in the mocap frame). Only store it here;
  // the controller converts it at its next step. This runs in a different task
  // from the controller, so keep it short.
  pose_x = meas->x;
  pose_y = meas->y;
  pose_z = meas->z;
  pose_qx = meas->quat.x;
  pose_qy = meas->quat.y;
  pose_qz = meas->quat.z;
  pose_qw = meas->quat.w;
  mocap_count++;
  mocap_new = true;
}

// Wrap an angle to [-pi, pi]
static float wrapAngle(float a)
{
  while (a > M_PI_F) {
    a -= 2.0f * M_PI_F;
  }
  while (a < -M_PI_F) {
    a += 2.0f * M_PI_F;
  }
  return a;
}

// Convert the latest stored pose to measurements in the start frame
static void processMocap(void)
{
  mocap_new = false;
  float x = pose_x;
  float y = pose_y;
  float z = pose_z;
  float qx = pose_qx;
  float qy = pose_qy;
  float qz = pose_qz;
  float qw = pose_qw;

  // ZYX (yaw, pitch, roll) Euler angles, the same convention as the model
  // (R = Rz(psi) Ry(theta) Rx(phi)) and as the mocap angles logged by the client
  float psi_q = atan2f(2.0f * (qw * qz + qx * qy), 1.0f - 2.0f * (qy * qy + qz * qz));
  float sin_theta = fmaxf(-1.0f, fminf(1.0f, 2.0f * (qw * qy - qz * qx)));
  float theta_q = asinf(sin_theta);
  float phi_q = atan2f(2.0f * (qw * qx + qy * qz), 1.0f - 2.0f * (qx * qx + qy * qy));

  // Body frame origin is d_1 below the marker deck, along the body z axis
  // (third column of R)
  float r13 = 2.0f * (qx * qz + qw * qy);
  float r23 = 2.0f * (qy * qz - qw * qx);
  float r33 = 1.0f - 2.0f * (qx * qx + qy * qy);
  float b_x = x - d_1 * r13;
  float b_y = y - d_1 * r23;
  float b_z = z - d_1 * r33;

  bool first = !mocap_origin_set;
  if (first) {
    // Start frame: origin on the ground below the drone, x along its heading
    mocap_x0 = b_x;
    mocap_y0 = b_y;
    mocap_z0 = b_z - d_2;
    mocap_psi0 = psi_q;
    mocap_origin_set = true;
  }

  // Express in the start frame (rotate about z by -psi0; this leaves theta
  // and phi unchanged)
  float dx = b_x - mocap_x0;
  float dy = b_y - mocap_y0;
  float c0 = cosf(mocap_psi0);
  float s0 = sinf(mocap_psi0);
  p_x_meas = c0 * dx + s0 * dy;
  p_y_meas = -s0 * dx + c0 * dy;
  p_z_meas = b_z - mocap_z0;
  psi_meas = wrapAngle(psi_q - mocap_psi0);
  theta_meas = theta_q;
  phi_meas = phi_q;
  mocap_age = 0;

  if (first) {
    // Start the estimate at the first measurement, at rest
    p_x = p_x_meas;
    p_y = p_y_meas;
    p_z = p_z_meas;
    psi = psi_meas;
    theta = theta_meas;
    phi = phi_meas;
    v_x = 0.0f;
    v_y = 0.0f;
    v_z = 0.0f;
  }
}

void ae483UpdateWithData(const struct AE483Data* data)
{
  // This function will be called each time AE483-specific data are sent
  // from the client to the drone. You will have to write code to handle
  // these data. For the example AE483Data struct, these data are:
  //
  //  data->x         float
  //  data->y         float
  //  data->z         float
  //
  // Exactly what "x", "y", and "z" mean in this context is up to you.
}


void controllerAE483Init(void)
{
  // Do nothing
}

bool controllerAE483Test(void)
{
  // Do nothing (test is always passed)
  return true;
}

void controllerAE483(control_t *control,
                     const setpoint_t *setpoint,
                     const sensorData_t *sensors,
                     const state_t *state,
                     const stabilizerStep_t stabilizerStep)
{
  // Make sure this function only runs at 500 Hz
  if (!RATE_DO_EXECUTE(ATTITUDE_RATE, stabilizerStep)) {
    return;
  }

  // Desired position
  p_x_des = setpoint->position.x;
  p_y_des = setpoint->position.y;
  p_z_des = setpoint->position.z;

  // Desired velocity, in the world frame. The controller's velocities are in
  // the yaw frame, which matches the world frame for the yaw = 0 flights we fly.
  v_x_des = setpoint->velocity.x;
  v_y_des = setpoint->velocity.y;
  v_z_des = setpoint->velocity.z;

  // Measurements
  w_x = radians(sensors->gyro.x);
  w_y = radians(sensors->gyro.y);
  w_z = radians(sensors->gyro.z);
  a_z = g * sensors->acc.z;
  n_x = flow_dpixelx;
  n_y = flow_dpixely;
  r = tof_distance;

  // Torques by finite difference
  tau_x = J_x * (w_x - w_x_old) / dt;
  tau_y = J_y * (w_y - w_y_old) / dt;
  w_x_old = w_x;
  w_y_old = w_y;

  if (reset_observer) {
    p_x = 0.0f;
    p_y = 0.0f;
    p_z = 0.0f;
    psi = 0.0f;
    theta = 0.0f;
    phi = 0.0f;
    v_x = 0.0f;
    v_y = 0.0f;
    v_z = 0.0f;
    // Take a new start frame from the next mocap pose
    mocap_origin_set = false;
    reset_observer = false;
    flown_once = false;
  }

  // Mocap: convert a newly arrived pose, otherwise count how old the last one is
  if (mocap_new) {
    processMocap();
  } else if (mocap_age < UINT16_MAX) {
    mocap_age++;
  }

  // State estimates
  if (!gains_are_set) {
    // Do not update the state estimates (either with the default or
    // the custom observer) until after gains are set, a process that
    // can take several seconds.

  } else if (use_observer) {

    // Measurement error C x - y (zero, i.e. prediction only, if mocap is
    // missing or older than mocap_stale_steps)
    float err[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    if (mocap_origin_set && mocap_age <= mocap_stale_steps) {
      err[0] = p_x - p_x_meas;
      err[1] = p_y - p_y_meas;
      err[2] = p_z - p_z_meas;
      err[3] = wrapAngle(psi - psi_meas);
      err[4] = theta - theta_meas;
      err[5] = phi - phi_meas;
    }

    // Correction L (C x - y) for each state
    float corr[9];
    for (int i = 0; i < 9; i++) {
      corr[i] = 0.0f;
      for (int j = 0; j < 6; j++) {
        corr[i] += L[i][j] * err[j];
      }
    }

    // State derivatives, all from the current estimate (same as run_observer
    // in observer_design.ipynb), then one forward Euler step
    float p_x_dot = v_x - corr[0];
    float p_y_dot = v_y - corr[1];
    float p_z_dot = v_z - corr[2];
    float psi_dot = w_z - corr[3];
    float theta_dot = w_y - corr[4];
    float phi_dot = w_x - corr[5];
    float v_x_dot = g * theta - corr[6];
    float v_y_dot = -g * phi - corr[7];
    float v_z_dot = a_z - g - corr[8];

    p_x += dt * p_x_dot;
    p_y += dt * p_y_dot;
    p_z += dt * p_z_dot;
    psi += dt * psi_dot;
    theta += dt * theta_dot;
    phi += dt * phi_dot;
    v_x += dt * v_x_dot;
    v_y += dt * v_y_dot;
    v_z += dt * v_z_dot;

  } else {
    p_x = state->position.x;
    p_y = state->position.y;
    p_z = state->position.z;
    psi = radians(state->attitude.yaw);
    theta = - radians(state->attitude.pitch);
    phi = radians(state->attitude.roll);
    v_x = state->velocity.x*cosf(psi)*cosf(theta) + state->velocity.y*sinf(psi)*cosf(theta) - state->velocity.z*sinf(theta);
    v_y = state->velocity.x*(sinf(phi)*sinf(theta)*cosf(psi) - sinf(psi)*cosf(phi)) + state->velocity.y*(sinf(phi)*sinf(psi)*sinf(theta) + cosf(phi)*cosf(psi)) + state->velocity.z*sinf(phi)*cosf(theta);
    v_z = state->velocity.x*(sinf(phi)*sinf(psi) + sinf(theta)*cosf(phi)*cosf(psi)) + state->velocity.y*(-sinf(phi)*cosf(psi) + sinf(psi)*sinf(theta)*cosf(phi)) + state->velocity.z*cosf(phi)*cosf(theta);
  }

  // A large initial heading error is outside this controller's hover model.
  // Check only before starting; do not cut the motors for a heading change in flight.
  // _nikita: 5 deg guards the first takeoff (a wrong heading there means mocap is
  // tracking the wrong object, Dec 4). A restart after a touchdown on the same
  // flight gets restart_psi_max: the heading wanders -4..+7 deg in normal flight,
  // and path_land_nikita run 1 settled at +6.2 deg after the drop and could not
  // restart.
  float start_psi_max = flown_once ? radians(restart_psi_max) : radians(5.0f);
  bool bad_start_heading = !control_started && (!isfinite(psi) || fabsf(psi) > start_psi_max);
  // With the mocap observer, never start without a mocap start frame
  bool no_mocap_start = !control_started && use_observer && !mocap_origin_set;
  if (setpoint->mode.z == modeDisable || !gains_are_set || bad_start_heading || no_mocap_start) {
    // If there is no desired position, then all
    // motor power commands should be zero

    if (setpoint->mode.z == modeDisable || !gains_are_set) {
      control_started = false;
    }
    // Never start (or continue) a release while the motors are off
    rel_phase = 0;
    rel_trigger_seen = rel_trigger;
    yaw_phase = 0;
    yaw_trigger_seen = yaw_trigger;
    gt_phase = 0;
    gt_trigger_seen = gt_trigger;
    if (setpoint->mode.z == modeDisable) {
      gt_killed = false;
    }
    if (setpoint->mode.z == modeDisable) {
      rel_killed = false;
    }
    e_x = 0.0f;
    e_y = 0.0f;
    e_z = 0.0f;
    m_1 = 0;
    m_2 = 0;
    m_3 = 0;
    m_4 = 0;
  } else {
    // Otherwise, motor power commands should be
    // chosen by the controller
    control_started = true;
    flown_once = true;

    // Start a release when the client bumps rel_trigger
    if (rel_trigger != rel_trigger_seen) {
      rel_trigger_seen = rel_trigger;
      if (rel_phase == 0 && yaw_phase == 0 && gt_phase == 0) {
        rel_phase = (rel_windup_angle > 0.0f) ? 5 : 1;
        rel_steps = 0;
        rel_count++;
      }
    }

    // Start a yaw shake when the client bumps yaw_trigger (never during a release)
    if (yaw_trigger != yaw_trigger_seen) {
      yaw_trigger_seen = yaw_trigger;
      if (yaw_phase == 0 && rel_phase == 0 && gt_phase == 0 && yaw_n > 0) {
        yaw_phase = 1;
        yaw_steps = 0;
        yaw_count++;
      }
    }

    // Start a ground tilt when the client bumps gt_trigger (only with nothing else running)
    if (gt_trigger != gt_trigger_seen) {
      gt_trigger_seen = gt_trigger;
      if (gt_phase == 0 && rel_phase == 0 && yaw_phase == 0) {
        gt_phase = 1;
        gt_steps = 0;
        gt_hold_steps = 0;
        gt_lower_steps = 0;
        gt_base = gt_r0;
      }
    }

    // Estimate e_x, e_y, e_z by Forward Euler (frozen during a release, a
    // yaw shake or a ground tilt, so the deliberate maneuver does not wind them up)
    if (rel_phase == 0 && yaw_phase == 0 && gt_phase == 0) {
      e_x += dt * (p_x - p_x_des);
      e_y += dt * (p_y - p_y_des);
      e_z += dt * (p_z - p_z_des);
    }

    tau_x_cmd = eq_tau_x_cmd - (k_tau_x_cmd_p_y * (p_y - p_y_des) + k_tau_x_cmd_phi * phi + k_tau_x_cmd_v_y * (v_y - v_y_des) + k_tau_x_cmd_w_x * w_x + k_tau_x_cmd_tau_x * tau_x + k_tau_x_cmd_e_y * e_y);
    tau_y_cmd = eq_tau_y_cmd - (k_tau_y_cmd_p_x * (p_x - p_x_des) + k_tau_y_cmd_theta * theta + k_tau_y_cmd_v_x * (v_x - v_x_des) + k_tau_y_cmd_w_y * w_y + k_tau_y_cmd_tau_y * tau_y + k_tau_y_cmd_e_x * e_x);
    tau_z = eq_tau_z - (k_tau_z_psi * psi + k_tau_z_w_z * w_z);
    f_z = eq_f_z - (k_f_z_p_z * (p_z - p_z_des) + k_f_z_v_z * (v_z - v_z_des) + k_f_z_e_z * e_z);

    if (rel_phase != 0) {
      float ang = (rel_axis == 0) ? phi : theta;
      float target = radians(rel_angle);
      rel_steps++;
      float t_phase = rel_steps * dt;

      float rate = (rel_axis == 0) ? w_x : w_y;
      float dir = (target >= 0.0f) ? 1.0f : -1.0f;

      // Phase changes
      if ((rel_phase < 3 || rel_phase == 5) && fabsf(ang) > radians(rel_max_angle)) {
        rel_phase = 3;
        rel_steps = 0;
      } else if (rel_phase == 5 &&
                 (t_phase >= rel_t_windup ||
                  -dir * ang >= radians(rel_windup_angle) - radians(rel_windup_tol))) {
        // Wound up (or out of time): start the real tilt from here
        rel_phase = 1;
        rel_steps = 0;
      } else if (rel_phase == 1 && t_phase >= rel_t_cut) {
        rel_phase = 2;
        rel_steps = 0;
      } else if (rel_phase == 2 &&
                 (t_phase >= rel_t_tilt ||
                  dir * ang >= fabsf(target) - radians(rel_ang_tol) ||
                  (t_phase >= 0.02f && dir * rate < 0.0f &&
                   (rel_windup_angle <= 0.0f || dir * ang > 0.0f)))) {
        // Reached the tilt, or stopped rotating toward it (run 2 peaked at
        // -28.7 deg and then sat tilted until the timeout). After a wind-up
        // the drone may still be swinging back when phase 2 starts, so that
        // only counts once it is past level toward the target.
        rel_phase = 3;
        rel_steps = 0;
      } else if (rel_phase == 3 && t_phase >= rel_t_level &&
                 ((fabsf(phi) < radians(5.0f) && fabsf(theta) < radians(5.0f) &&
                   fabsf(w_x) < 1.0f && fabsf(w_y) < 1.0f &&
                   fabsf(v_x) < rel_v_done && fabsf(v_y) < rel_v_done) ||
                  t_phase >= rel_t_level_max)) {
        rel_phase = 4;
        rel_steps = 0;
      } else if (rel_phase == 4 && t_phase >= rel_t_recover) {
        rel_phase = 0;
      }
    }

    if (rel_phase != 0) {
      // Steady torque that normally holds the drone level (CG offset of the
      // box and payload): the LQR's own torque command, averaged over the
      // last 0.5 s before the release. Run 3 used the integrator terms alone
      // (about 1.5e-3 N m against a real 5.7e-4), which held the tilt at -16
      // deg and kept braking about 10 deg off target.
      float trim_x = rel_trim_x;
      float trim_y = rel_trim_y;

      // Attitude targets
      float ang_target_x = 0.0f;
      float ang_target_y = 0.0f;
      if (rel_phase == 5) {
        // Wind-up: the other way from rel_angle
        float w = (rel_angle >= 0.0f ? -1.0f : 1.0f) * radians(rel_windup_angle);
        if (rel_axis == 0) {
          ang_target_x = w;
        } else {
          ang_target_y = w;
        }
      } else if (rel_phase <= 2) {
        if (rel_axis == 0) {
          ang_target_x = radians(rel_angle);
        } else {
          ang_target_y = radians(rel_angle);
        }
      } else if (rel_phase == 3) {
        // Brake the sideways speed with a small tilt the other way. Positive
        // phi accelerates toward -y, positive theta toward +x.
        float b = radians(rel_brake_max);
        ang_target_x = fmaxf(-b, fminf(b, rel_k_brake * v_y));
        ang_target_y = fmaxf(-b, fminf(b, -rel_k_brake * v_x));
      }
      rel_target = (rel_axis == 0) ? ang_target_x : ang_target_y;

      if (rel_phase <= 3 || rel_phase == 5) {
        tau_x_cmd = trim_x - (rel_k_ang * (phi - ang_target_x) + rel_k_w * w_x);
        tau_y_cmd = trim_y - (rel_k_ang * (theta - ang_target_y) + rel_k_w * w_y);
      } else {
        // Recover: LQR, but it sees at most rel_p_err_max of position error,
        // so a drift left over from braking does not saturate the motors
        float e_px = fmaxf(-rel_p_err_max, fminf(rel_p_err_max, p_x - p_x_des));
        float e_py = fmaxf(-rel_p_err_max, fminf(rel_p_err_max, p_y - p_y_des));
        tau_x_cmd = eq_tau_x_cmd - (k_tau_x_cmd_p_y * e_py + k_tau_x_cmd_phi * phi + k_tau_x_cmd_v_y * (v_y - v_y_des) + k_tau_x_cmd_w_x * w_x + k_tau_x_cmd_tau_x * tau_x + k_tau_x_cmd_e_y * e_y);
        tau_y_cmd = eq_tau_y_cmd - (k_tau_y_cmd_p_x * e_px + k_tau_y_cmd_theta * theta + k_tau_y_cmd_v_x * (v_x - v_x_des) + k_tau_y_cmd_w_y * w_y + k_tau_y_cmd_tau_y * tau_y + k_tau_y_cmd_e_x * e_x);
      }

      // Thrust: cut in phase 1; otherwise the normal law, scaled up by the
      // tilt so the vertical part matches (cos limited to 0.5, i.e. 60 deg)
      if (rel_phase == 1) {
        f_z = rel_cut_frac * eq_f_z;
      } else {
        f_z = f_z / fmaxf(0.5f, cosf(phi) * cosf(theta));
      }

      // Motor allocation: torque before thrust, but thrust never below the
      // floor. Run 2 let torque take half the motor range, which halved thrust.
      // In recovery thrust comes first (floor = the full thrust command): run 3
      // traded thrust for torque there and sank from 49 cm to 3 cm.
      float m_floor = 143795.3f * ((rel_phase == 4) ? f_z : fminf(rel_fz_min_frac * eq_f_z, f_z));
      float m_f = fminf(65535.0f, 143795.3f * f_z);
      float need = (fabsf(tau_x_cmd) + fabsf(tau_y_cmd)) * 4424470.1f;
      if (need > fminf(m_f, 65535.0f - m_f)) {
        m_f = fmaxf(m_floor, fminf(m_f, 65535.0f - need));
      }
      float d_max = fmaxf(0.0f, fminf(m_f, 65535.0f - m_f));
      if (need > d_max) {
        tau_x_cmd *= d_max / need;
        tau_y_cmd *= d_max / need;
      }
      f_z = m_f / 143795.3f;
    } else {
      rel_target = 0.0f;
      // Track the LQR's steady torque (0.5 s low-pass) for the release trim
      rel_trim_x += (dt / 0.5f) * (tau_x_cmd - rel_trim_x);
      rel_trim_y += (dt / 0.5f) * (tau_y_cmd - rel_trim_y);
    }
    // _nikita yaw shake: replace the LQR yaw torque (roll, pitch and thrust
    // stay on the normal LQR, which runs first and keeps priority)
    if (yaw_phase == 0) {
      // Steady yaw torque the LQR needs to hold heading (0.5 s low-pass). The
      // drone has to fight about this much all the time (yaw_test_nikita run 1:
      // -1.5e-4 N m, half the shake torque), so it helps stop swings one way
      // and slows them the other. Used in the stop prediction.
      yaw_trim += (dt / 0.5f) * (tau_z - yaw_trim);
    } else {
      // Motor commands without yaw. Positive tau_z raises m_2, m_4 and lowers
      // m_1, m_3. For each direction: u = how far the raised pair can go up,
      // l = how far the lowered pair may go down. l > u trades thrust for
      // yaw torque, up to yaw_drop of the total thrust (the drone sinks
      // briefly; it cannot climb, the raised pair is already near max).
      float b1 = -4424470.1f * tau_x_cmd - 4424470.1f * tau_y_cmd + 143795.3f * f_z;
      float b2 = -4424470.1f * tau_x_cmd + 4424470.1f * tau_y_cmd + 143795.3f * f_z;
      float b3 =  4424470.1f * tau_x_cmd + 4424470.1f * tau_y_cmd + 143795.3f * f_z;
      float b4 =  4424470.1f * tau_x_cmd - 4424470.1f * tau_y_cmd + 143795.3f * f_z;
      float half_sum = 0.5f * (b1 + b2 + b3 + b4);
      float u_ccw = yaw_frac * fmaxf(0.0f, 65535.0f - fmaxf(b2, b4));
      float l_ccw = fminf(yaw_frac * fmaxf(0.0f, fminf(b1, b3)), u_ccw + yaw_drop * half_sum);
      float u_cw = yaw_frac * fmaxf(0.0f, 65535.0f - fmaxf(b1, b3));
      float l_cw = fminf(yaw_frac * fmaxf(0.0f, fminf(b2, b4)), u_cw + yaw_drop * half_sum);
      float tz_ccw = 0.5f * (u_ccw + l_ccw) / 41483627.4f;   // largest +tau_z (N m)
      float tz_cw = 0.5f * (u_cw + l_cw) / 41483627.4f;      // largest -tau_z (N m, magnitude)
      // Without the thrust trade (yaw_drop = 0), for the return
      float tz_ccw0 = fminf(u_ccw, l_ccw) / 41483627.4f;
      float tz_cw0 = fminf(u_cw, l_cw) / 41483627.4f;

      yaw_steps++;
      float t_yaw = yaw_steps * dt;
      if (yaw_phase != 255 && fabsf(psi) > radians(yaw_max_psi)) {
        yaw_phase = 255;
        yaw_steps = 0;
      }
      if (yaw_phase != 255) {
        // Swing k: odd = clockwise (psi down), even = counterclockwise
        float s = (yaw_phase % 2 == 1) ? -1.0f : 1.0f;
        // What stops this swing: the next swing's full push, or after the
        // last swing the return, which does not trade thrust
        float tz_stop = (yaw_phase >= yaw_n) ? ((s > 0.0f) ? tz_cw0 : tz_ccw0)
                                             : ((s > 0.0f) ? tz_cw : tz_ccw);
        // Net acceleration along the swing from the torque commanded last
        // step (it keeps acting for about one motor lag), and the net
        // deceleration the reverse torque will give, both with the steady
        // disturbance (-yaw_trim) included
        float a_now = s * (yaw_tau_last - yaw_trim) / yaw_J_z;
        float w_pred = fmaxf(0.0f, s * w_z + fmaxf(0.0f, a_now) * yaw_lag);
        float a_stop = fmaxf((tz_stop + s * yaw_trim) / yaw_J_z, 1.0f);
        float stop = s * psi + yaw_stop_gain * (w_pred * yaw_lag + w_pred * w_pred / (2.0f * a_stop));
        if (stop >= radians(yaw_amp) || t_yaw >= yaw_t_swing) {
          yaw_phase = (yaw_phase >= yaw_n) ? 255 : yaw_phase + 1;
          yaw_steps = 0;
        }
      }
      if (yaw_phase == 255) {
        // Return to psi = 0: PD at wn = yaw_wn, zeta = 1, on top of the
        // steady trim, within the room (no thrust trade)
        float tz = yaw_trim - (yaw_J_z * yaw_wn * yaw_wn * psi + 2.0f * yaw_wn * yaw_J_z * w_z);
        tau_z = fmaxf(-tz_cw0, fminf(tz_ccw0, tz));
        if ((fabsf(psi) < radians(3.0f) && fabsf(w_z) < 0.5f) || t_yaw >= yaw_t_return) {
          yaw_phase = 0;
        }
      } else {
        // Full push this way, paid for with up to yaw_drop of the thrust
        float s = (yaw_phase % 2 == 1) ? -1.0f : 1.0f;
        float u = (s > 0.0f) ? u_ccw : u_cw;
        float l = (s > 0.0f) ? l_ccw : l_cw;
        tau_z = s * 0.5f * (u + l) / 41483627.4f;
        f_z += 0.5f * (u - l) / 143795.3f;   // <= 0: the thrust given up
      }
    }
    yaw_tau_last = tau_z;

    // _nikita ground tilt: rear thrust only (applied to the motors after mixing)
    if (gt_phase != 0) {
      gt_steps++;
      if (gt_phase == 1) {
        gt_base += gt_ramp * dt;
        if (theta > radians(gt_lift)) {
          gt_phase = 2;
          gt_base -= gt_ramp * gt_lag;
        }
        gt_rear = gt_base;
      } else if (gt_phase == 2) {
        gt_hold_steps++;
        gt_rear = gt_base + gt_kp * (radians(gt_angle) - theta) - gt_kd * w_y;
        if (gt_hold_steps * dt >= gt_hold) {
          gt_phase = 3;
        }
      } else {
        gt_lower_steps++;
        float t_low = gt_lower_steps * dt;
        float target = gt_angle * fmaxf(0.0f, 1.0f - t_low / fmaxf(gt_lower, dt)) - 2.0f;
        gt_rear = gt_base + gt_kp * (radians(target) - theta) - gt_kd * w_y;
      }
      if (fabsf(theta) > radians(gt_max) || fabsf(phi) > radians(gt_max)) {
        gt_killed = true;
      }
    }

    // Method of power distrubution
    // (k_F, k_M corrected by the measured hover thrust - controller_design.ipynb section 4)
    m_1 = limitUint16( -4424470.1f * tau_x_cmd -4424470.1f * tau_y_cmd -41483627.4f * tau_z + 143795.3f * f_z );
    m_2 = limitUint16( -4424470.1f * tau_x_cmd + 4424470.1f * tau_y_cmd + 41483627.4f * tau_z + 143795.3f * f_z );
    m_3 = limitUint16( 4424470.1f * tau_x_cmd + 4424470.1f * tau_y_cmd -41483627.4f * tau_z + 143795.3f * f_z );
    m_4 = limitUint16( 4424470.1f * tau_x_cmd -4424470.1f * tau_y_cmd + 41483627.4f * tau_z + 143795.3f * f_z );

    // A release that tilts past rel_kill_angle has lost control: stop the
    // motors and keep them off until the client stops sending setpoints
    if (rel_phase != 0 && (fabsf(phi) > radians(rel_kill_angle) || fabsf(theta) > radians(rel_kill_angle))) {
      rel_killed = true;
    }
    // Ground tilt: front motors off, each rear motor gives half of R
    // (143795.3 per N of total thrust spread over 4 motors -> x2 for 2)
    if (gt_phase != 0) {
      uint16_t m_rear = limitUint16(2.0f * 143795.3f * fmaxf(0.0f, gt_rear) * eq_f_z);
      m_1 = 0;
      m_2 = m_rear;
      m_3 = m_rear;
      m_4 = 0;
      if ((gt_phase == 3 && gt_lower_steps * dt >= gt_lower && theta < radians(gt_flat))
          || gt_steps * dt >= gt_tmax) {
        gt_phase = 0;
      }
    }
    if (rel_killed || gt_killed) {
      m_1 = 0;
      m_2 = 0;
      m_3 = 0;
      m_4 = 0;
    }
  }

  // Do not spin the motors unless the gains have been sent by flight.py.
  // Without this, a drone that never received its gains would try to fly
  // with all gains equal to zero, which would end badly.
  if (!gains_are_set) {
    m_1 = 0;
    m_2 = 0;
    m_3 = 0;
    m_4 = 0;
  }

  // Apply motor power commands
  control->m1 = m_1;
  control->m2 = m_2;
  control->m3 = m_3;
  control->m4 = m_4;
}


//              1234567890123456789012345 <-- max total length
//              group   .name
LOG_GROUP_START(ae483log)
LOG_ADD(LOG_UINT16,      num_tof,                &tof_count)
LOG_ADD(LOG_UINT16,      num_flow,               &flow_count)
LOG_ADD(LOG_FLOAT,       p_x,                    &p_x)
LOG_ADD(LOG_FLOAT,       p_y,                    &p_y)
LOG_ADD(LOG_FLOAT,       p_z,                    &p_z)
LOG_ADD(LOG_FLOAT,       psi,                    &psi)
LOG_ADD(LOG_FLOAT,       theta,                  &theta)
LOG_ADD(LOG_FLOAT,       phi,                    &phi)
LOG_ADD(LOG_FLOAT,       v_x,                    &v_x)
LOG_ADD(LOG_FLOAT,       v_y,                    &v_y)
LOG_ADD(LOG_FLOAT,       v_z,                    &v_z)
LOG_ADD(LOG_FLOAT,       w_x,                    &w_x)
LOG_ADD(LOG_FLOAT,       w_y,                    &w_y)
LOG_ADD(LOG_FLOAT,       w_z,                    &w_z)
LOG_ADD(LOG_FLOAT,       p_x_des,                &p_x_des)
LOG_ADD(LOG_FLOAT,       p_y_des,                &p_y_des)
LOG_ADD(LOG_FLOAT,       p_z_des,                &p_z_des)
LOG_ADD(LOG_FLOAT,       v_x_des,                &v_x_des)
LOG_ADD(LOG_FLOAT,       v_y_des,                &v_y_des)
LOG_ADD(LOG_FLOAT,       v_z_des,                &v_z_des)
LOG_ADD(LOG_FLOAT,       tau_x,                  &tau_x)
LOG_ADD(LOG_FLOAT,       tau_y,                  &tau_y)
LOG_ADD(LOG_FLOAT,       tau_z,                  &tau_z)
LOG_ADD(LOG_FLOAT,       f_z,                    &f_z)
LOG_ADD(LOG_UINT16,      m_1,                    &m_1)
LOG_ADD(LOG_UINT16,      m_2,                    &m_2)
LOG_ADD(LOG_UINT16,      m_3,                    &m_3)
LOG_ADD(LOG_UINT16,      m_4,                    &m_4)
LOG_ADD(LOG_FLOAT,       tau_x_cmd,              &tau_x_cmd)
LOG_ADD(LOG_FLOAT,       tau_y_cmd,              &tau_y_cmd)
LOG_ADD(LOG_FLOAT,             e_x,                    &e_x)
LOG_ADD(LOG_FLOAT,             e_y,                    &e_y)
LOG_ADD(LOG_FLOAT,             e_z,                    &e_z) 
LOG_ADD(LOG_FLOAT,       n_x,                    &n_x)
LOG_ADD(LOG_FLOAT,       n_y,                    &n_y)
LOG_ADD(LOG_FLOAT,       r,                      &r)
LOG_ADD(LOG_FLOAT,       a_z,                    &a_z)
LOG_ADD(LOG_UINT16,      num_mocap,              &mocap_count)
LOG_ADD(LOG_UINT16,      mocap_age,              &mocap_age)
LOG_ADD(LOG_FLOAT,       p_x_mocap,              &p_x_meas)
LOG_ADD(LOG_FLOAT,       p_y_mocap,              &p_y_meas)
LOG_ADD(LOG_FLOAT,       p_z_mocap,              &p_z_meas)
LOG_ADD(LOG_FLOAT,       psi_mocap,              &psi_meas)
LOG_ADD(LOG_FLOAT,       theta_mocap,            &theta_meas)
LOG_ADD(LOG_FLOAT,       phi_mocap,              &phi_meas)
LOG_ADD(LOG_UINT8,       rel_phase,              &rel_phase)
LOG_ADD(LOG_UINT16,      rel_count,              &rel_count)
LOG_ADD(LOG_FLOAT,       rel_target,             &rel_target)
LOG_ADD(LOG_UINT8,       rel_killed,             &rel_killed)
LOG_ADD(LOG_FLOAT,       rel_trim_x,             &rel_trim_x)
LOG_ADD(LOG_FLOAT,       rel_trim_y,             &rel_trim_y)
LOG_ADD(LOG_UINT8,       yaw_phase,              &yaw_phase)
LOG_ADD(LOG_UINT16,      yaw_count,              &yaw_count)
LOG_ADD(LOG_FLOAT,       yaw_trim,               &yaw_trim)
LOG_ADD(LOG_UINT8,       gt_phase,               &gt_phase)
LOG_ADD(LOG_UINT8,       gt_killed,              &gt_killed)
LOG_GROUP_STOP(ae483log)

//                1234567890123456789012345 <-- max total length
//                group   .name
PARAM_GROUP_START(ae483rel)
PARAM_ADD(PARAM_UINT16,    trigger,                 &rel_trigger)
PARAM_ADD(PARAM_UINT8,     axis,                    &rel_axis)
PARAM_ADD(PARAM_FLOAT,     angle,                   &rel_angle)
PARAM_ADD(PARAM_FLOAT,     t_cut,                   &rel_t_cut)
PARAM_ADD(PARAM_FLOAT,     cut_frac,                &rel_cut_frac)
PARAM_ADD(PARAM_FLOAT,     t_tilt,                  &rel_t_tilt)
PARAM_ADD(PARAM_FLOAT,     ang_tol,                 &rel_ang_tol)
PARAM_ADD(PARAM_FLOAT,     k_brake,                 &rel_k_brake)
PARAM_ADD(PARAM_FLOAT,     brake_max,               &rel_brake_max)
PARAM_ADD(PARAM_FLOAT,     v_done,                  &rel_v_done)
PARAM_ADD(PARAM_FLOAT,     t_level,                 &rel_t_level)
PARAM_ADD(PARAM_FLOAT,     t_level_max,             &rel_t_level_max)
PARAM_ADD(PARAM_FLOAT,     t_recover,               &rel_t_recover)
PARAM_ADD(PARAM_FLOAT,     p_err_max,               &rel_p_err_max)
PARAM_ADD(PARAM_FLOAT,     fz_min_frac,             &rel_fz_min_frac)
PARAM_ADD(PARAM_FLOAT,     kill_angle,              &rel_kill_angle)
PARAM_ADD(PARAM_FLOAT,     k_ang,                   &rel_k_ang)
PARAM_ADD(PARAM_FLOAT,     k_w,                     &rel_k_w)
PARAM_ADD(PARAM_FLOAT,     max_angle,               &rel_max_angle)
PARAM_ADD(PARAM_FLOAT,     windup_angle,            &rel_windup_angle)
PARAM_ADD(PARAM_FLOAT,     windup_tol,              &rel_windup_tol)
PARAM_ADD(PARAM_FLOAT,     t_windup,                &rel_t_windup)
PARAM_GROUP_STOP(ae483rel)

PARAM_GROUP_START(ae483nik)
PARAM_ADD(PARAM_FLOAT,     restart_psi,             &restart_psi_max)
PARAM_ADD(PARAM_UINT16,    gt_trigger,              &gt_trigger)
PARAM_ADD(PARAM_FLOAT,     gt_angle,                &gt_angle)
PARAM_ADD(PARAM_FLOAT,     gt_r0,                   &gt_r0)
PARAM_ADD(PARAM_FLOAT,     gt_ramp,                 &gt_ramp)
PARAM_ADD(PARAM_FLOAT,     gt_lift,                 &gt_lift)
PARAM_ADD(PARAM_FLOAT,     gt_lag,                  &gt_lag)
PARAM_ADD(PARAM_FLOAT,     gt_kp,                   &gt_kp)
PARAM_ADD(PARAM_FLOAT,     gt_kd,                   &gt_kd)
PARAM_ADD(PARAM_FLOAT,     gt_hold,                 &gt_hold)
PARAM_ADD(PARAM_FLOAT,     gt_lower,                &gt_lower)
PARAM_ADD(PARAM_FLOAT,     gt_flat,                 &gt_flat)
PARAM_ADD(PARAM_FLOAT,     gt_tmax,                 &gt_tmax)
PARAM_ADD(PARAM_FLOAT,     gt_max,                  &gt_max)
PARAM_GROUP_STOP(ae483nik)

PARAM_GROUP_START(ae483yaw)
PARAM_ADD(PARAM_UINT16,    trigger,                 &yaw_trigger)
PARAM_ADD(PARAM_FLOAT,     amp,                     &yaw_amp)
PARAM_ADD(PARAM_UINT8,     n,                       &yaw_n)
PARAM_ADD(PARAM_FLOAT,     frac,                    &yaw_frac)
PARAM_ADD(PARAM_FLOAT,     J_z,                     &yaw_J_z)
PARAM_ADD(PARAM_FLOAT,     lag,                     &yaw_lag)
PARAM_ADD(PARAM_FLOAT,     t_swing,                 &yaw_t_swing)
PARAM_ADD(PARAM_FLOAT,     wn,                      &yaw_wn)
PARAM_ADD(PARAM_FLOAT,     t_return,                &yaw_t_return)
PARAM_ADD(PARAM_FLOAT,     max_psi,                 &yaw_max_psi)
PARAM_ADD(PARAM_FLOAT,     drop,                    &yaw_drop)
PARAM_ADD(PARAM_FLOAT,     stop_gain,               &yaw_stop_gain)
PARAM_GROUP_STOP(ae483yaw)

//                1234567890123456789012345 <-- max total length
//                group   .name
PARAM_GROUP_START(ae483par)
PARAM_ADD(PARAM_UINT8,     use_observer,            &use_observer)
PARAM_ADD(PARAM_UINT8,     reset_observer,          &reset_observer)
PARAM_ADD(PARAM_UINT8,     gains_are_set,           &gains_are_set)
PARAM_GROUP_STOP(ae483par)

//                1234567890123456789012345 <-- max total length
//                group .name
PARAM_GROUP_START(ae483g)
PARAM_ADD(PARAM_FLOAT,   eq_tau_x_cmd,            &eq_tau_x_cmd)
PARAM_ADD(PARAM_FLOAT,   k_tau_x_cmd_p_y,         &k_tau_x_cmd_p_y)
PARAM_ADD(PARAM_FLOAT,   k_tau_x_cmd_phi,         &k_tau_x_cmd_phi)
PARAM_ADD(PARAM_FLOAT,   k_tau_x_cmd_v_y,         &k_tau_x_cmd_v_y)
PARAM_ADD(PARAM_FLOAT,   k_tau_x_cmd_w_x,         &k_tau_x_cmd_w_x)
PARAM_ADD(PARAM_FLOAT,   k_tau_x_cmd_tau_x,       &k_tau_x_cmd_tau_x)
PARAM_ADD(PARAM_FLOAT,   k_tau_x_cmd_e_y,         &k_tau_x_cmd_e_y)
PARAM_ADD(PARAM_FLOAT,   eq_tau_y_cmd,            &eq_tau_y_cmd)
PARAM_ADD(PARAM_FLOAT,   k_tau_y_cmd_p_x,         &k_tau_y_cmd_p_x)
PARAM_ADD(PARAM_FLOAT,   k_tau_y_cmd_theta,       &k_tau_y_cmd_theta)
PARAM_ADD(PARAM_FLOAT,   k_tau_y_cmd_v_x,         &k_tau_y_cmd_v_x)
PARAM_ADD(PARAM_FLOAT,   k_tau_y_cmd_w_y,         &k_tau_y_cmd_w_y)
PARAM_ADD(PARAM_FLOAT,   k_tau_y_cmd_tau_y,       &k_tau_y_cmd_tau_y)
PARAM_ADD(PARAM_FLOAT,   k_tau_y_cmd_e_x,         &k_tau_y_cmd_e_x)
PARAM_ADD(PARAM_FLOAT,   eq_tau_z,                &eq_tau_z)
PARAM_ADD(PARAM_FLOAT,   k_tau_z_psi,             &k_tau_z_psi)
PARAM_ADD(PARAM_FLOAT,   k_tau_z_w_z,             &k_tau_z_w_z)
PARAM_ADD(PARAM_FLOAT,   eq_f_z,                  &eq_f_z)
PARAM_ADD(PARAM_FLOAT,   k_f_z_p_z,               &k_f_z_p_z)
PARAM_ADD(PARAM_FLOAT,   k_f_z_v_z,               &k_f_z_v_z)
PARAM_ADD(PARAM_FLOAT,   k_f_z_e_z,               &k_f_z_e_z)
PARAM_GROUP_STOP(ae483g)


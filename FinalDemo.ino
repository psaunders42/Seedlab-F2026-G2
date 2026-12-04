// Travis Plumb + Tomas Padilla
// Final Demo Code (built on the Demo 2 code)
//
// The Pi (final_demo.py) sends every ID-0 marker it sees, closest first:
// bearing (deg, + = left), horizontal range from the camera (in), and the arrow.
// This sketch picks the next marker on the path and runs the loop below.
//
// Run steps
//   STARTUP    wait for the first packet from the Pi
//   LOOK       stand still, let the camera catch up, average a few frames of the
//              next marker (marker 1: closest card; later: the card nearest the last one)
//   TURN       align with it, or take a sweep / search step if nothing was seen
//   DRIVE      straight drive until the axle is STANDOFF_IN from the marker
//   AT_MARKER  settle the arrow (votes from the approach + frames at the marker)
//   TURN       ARROW_TURN_DEG toward the arrow, then LOOK for the next marker
//   DONE       a full search found nothing in range (end of path), or MAX_MARKERS

#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// ---------------- Run options ----------------
const bool TURN_AT_MARKERS = true;         // false = stop at the first marker (Demo 2 style)
const bool STOP_IF_NO_ARROW = false;       // true = ANY marker with no readable arrow ends the run
const byte MIN_PATH_MARKERS = 5;           // the path has 5 to 8 markers: an arrowless marker before this is a misread
const byte NO_ARROW_MIN_FRAMES = 4;        // need this many close frames of the marker to call it arrowless
const byte NO_ARROW_MAX_READS = 2;         // ...with at most this many arrow reads (stray reads happen)
// and arrow reads in at most 1/4 of those frames (real arrows were read in nearly every close frame)
const bool FAULT_ON_MOVE_TIMEOUT = false;  // false = log a stuck move and keep going

// ---------------- Robot measurements ----------------
constexpr float CAMERA_X_IN     = 3.25;  // camera lens in front of the axle (in) !!! measure
constexpr float CAMERA_Y_IN     = 0.0;   // camera left of center (in)
constexpr float STANDOFF_IN     = 13.0;  // axle-to-marker stop distance; must stay under 18 in
constexpr float WHEEL_RADIUS_IN = 3.0;
constexpr float WHEEL_BASE_IN   = 14.0;
constexpr float RIGHT_TRIM = 1.023;  // raise to make the right wheel go farther on a drive
constexpr float LEFT_TRIM  = 1.013;  // raise to make the left wheel go farther on a drive
constexpr float TURN_TRIM  = 0.995;  // raise if 90 deg turns come up short
constexpr float R_RIGHT_IN = WHEEL_RADIUS_IN / RIGHT_TRIM;
constexpr float R_LEFT_IN  = WHEEL_RADIUS_IN / LEFT_TRIM;
constexpr float BASE_EFF_IN = (R_RIGHT_IN + R_LEFT_IN) * TURN_TRIM * WHEEL_BASE_IN / (2.0 * WHEEL_RADIUS_IN);

// ---------------- Path rules (from the final demo instructions) ----------------
const byte  MAX_MARKERS        = 8;     // path has 5 to 8 markers
const float FIRST_MAX_RANGE_IN = 72.0;  // first marker starts 2-5 ft away (camera range + margin)
const float NEXT_MAX_FROM_LAST_IN = 66.0;  // 5 ft rule + 6 in for measurement error (real next markers measured 60.1-60.7 in)
const float NEXT_MAX_RANGE_IN  = 100.0; // sanity limit on camera range for later markers
const float VISITED_RADIUS_IN  = 20.0;  // ignore a marker this close to one already reached
const float ARROW_TURN_DEG     = 80.0;  // < 90 so a close next marker lands inside the camera view
const bool  USE_CARD_YAW       = true;  // turn relative to the card's facing, not the approach heading
const float YAW_MAX_RANGE_IN   = 20.0;  // card yaw is good to ~2 deg inside 20 in, 5-10 deg at 30 in
const byte  YAW_MIN_FRAMES     = 3;
const unsigned long YAW_WAIT_MS = 300;  // wait this long at most for card-yaw frames, then turn without it
const float YAW_MAX_CORR_DEG   = 40.0;  // ignore a yaw correction bigger than this

// ---------------- Looking ----------------
const unsigned long LOOK_SETTLE_MS = 250;  // ignore frames this long after stopping (raise if align turns repeat)
const byte  LOOK_FRAMES         = 3;      // frames of the target to average before acting
const byte  LOOK_MAX_FRAMES     = 12;     // seen + missed frames before deciding "not here"
const byte  LOOK_EMPTY_FRAMES   = 4;      // move on sooner when these frames show no marker at all
const float ASSOC_RADIUS_IN     = 10.0;   // readings closer than this are the same marker
const float ALIGN_TOL_DEG       = 2.5;    // drive with no turn if the axle bearing is within this
const float SKIP_RELOOK_DEG     = 10.0;   // smaller turns go straight into the drive (no second look)
const byte  MAX_ALIGNMENT_TURNS = 4;      // then drive anyway
constexpr unsigned long VISION_LATENCY_MS = 150;  // camera-to-I2C delay, for frames taken while moving
const unsigned long NO_PACKET_WARN_MS = 1000;
const unsigned long I2C_RESTART_MS = 1500;  // no packets this long: restart the I2C hardware

// ---------------- Searching ----------------
const int   SEARCH_DIR        = 1;      // +1 = counter-clockwise (left), as the instructions require
const float SEARCH_STEP_DEG   = 30.0;   // keep below the camera's horizontal field of view
const float SEARCH_BUDGET_DEG = 390.0;  // a full turn plus a step
const float SWEEP_DEG         = 25.0;   // after an arrow turn: peek toward the old marker side, then the other
const float FIRST_RANGE_RELAX = 1.4;    // second lap looking for marker 1 accepts this much more range
const byte  FIRST_SEARCH_LAPS = 2;

// ---------------- Arrow ----------------
const byte ARROW_UNKNOWN = 0;
const byte ARROW_LEFT    = 1;
const byte ARROW_RIGHT   = 2;
const byte ARROW_FALLBACK = ARROW_LEFT;            // turn used when no arrow was read
const float ARROW_FAR_MAX_RANGE_IN = 60.0;         // votes from looks closer than this count
const float ARROW_NEAR_RANGE_IN    = 50.0;         // arrow votes from the approach (reads at 30-50 in were good)
const byte  ARROW_NEAR_LEAD        = 3;            // near-vote lead that decides right away
const unsigned long ARROW_LOOK_TIMEOUT_MS = 1000;  // longest wait at a marker
const byte STILL_SAMPLES_NEEDED = 10;              // wheels fully stopped this many 10 ms samples before the arrow turn

// ---------------- Close-range re-aim during the drive ----------------
// Range from 5 ft away is only good to a few percent (the marker is ~30 px wide).
// Once the marker is close, re-estimate where it is and move the stop point.
const bool  REFINE_ON_APPROACH  = true;
const float REFINE_RANGE_IN     = 32.0;  // use frames closer than this
const byte  REFINE_FRAMES       = 3;     // re-aim after this many frames (and again after twice as many)
const float REFINE_MAX_CHANGE_IN = 6.0;  // ignore a correction bigger than this (bad frames)

// ---------------- Motion control (Demo 1/2 values) ----------------
const unsigned long SAMPLE_MS = 10;
const float COUNTS_PER_REV = 3200.0;
const float Kp_pos = 7;
const float Ki_pos = 0.2;
const float Kp = 2;
const float Battery_Voltage = 7.8;
const float INTEGRAL_LIMIT = 2.0;
const float TURN_MAX_WHEEL_SPEED = 2.5;   // rad/s, raise once turns are accurate
const float DRIVE_MAX_WHEEL_SPEED = 6.0;  // rad/s (x 3 in wheel = 18 in/s top speed); was 3.0, try 8.0 if stops stay accurate
const float MAX_WHEEL_ACCEL = 12.0;
const float MAX_WHEEL_DECEL = 12.0;  // braking curve: slow down early enough to stop smoothly (rad/s^2)
const float K_SYNC = 2.0;
const float POS_TOL_RAD = 0.08;
const float SPEED_TOL_RAD_S = 0.25;
const int SETTLE_SAMPLES = 10;
const float DEG2RAD = PI / 180.0;

// ---------------- Pins ----------------
const int enablePin = 4;
const int signPin[2] = {7, 8};
const int pwmPin[2] = {9, 10};
const int Apin = 2;  // m1 interrupt
const int Bpin = 5;  // m1 digital
const int Cpin = 3;  // m2 interrupt
const int Dpin = 6;  // m2 digital
const int RIGHT_IDX = 1;
const int LEFT_IDX = 0;
const int MOTOR_DIR[2] = {-1, -1};
const int ENCODER_DIR[2] = {-1, -1};

// ---------------- I2C ----------------
const byte ARD_ADDR = 8;
const byte CMD_FRAME = 0x04;               // must match final_demo.py
const byte MAX_DET = 3;                    // markers per packet
const byte BYTES_PER_DET = 6;
const byte PACKET_DATA_LEN = 2 + BYTES_PER_DET * MAX_DET;  // bytes after the command byte
const int8_t YAW_UNKNOWN = -128;
volatile byte rx_buf[PACKET_DATA_LEN];
volatile bool new_frame = false;
volatile unsigned int rx_bad = 0;

// ---------------- Types ----------------
enum State : byte {
  ST_STARTUP = 0,
  ST_LOOK = 1,
  ST_TURN = 2,
  ST_DRIVE = 3,
  ST_AT_MARKER = 4,
  ST_DONE = 5,
  ST_FAULT = 6
};
enum ControlMode : byte { CTRL_OFF, CTRL_POSITION };
enum MoveType : byte { MOVE_NONE, MOVE_TURN, MOVE_DRIVE };
// what the robot is doing when a look comes up empty
enum SearchPhase : byte { SP_NONE, SP_AFTER_ARROW, SP_SWEEP1, SP_SWEEP2, SP_SEARCH };

struct Detection {
  float angle_deg;  // positive = left
  float range_in;   // camera to marker
  byte arrow;
  bool yaw_ok;
  float yaw_deg;    // direction into the card relative to the camera axis, positive = left
};
struct Frame {
  byte seq;
  byte count;
  Detection det[MAX_DET];  // closest first
};
struct Pose {
  float x, y, phi;
};

// ---------------- Encoders and wheels ----------------
volatile long rotation_count = 0;
volatile long rotation_count2 = 0;
long prev_pos1_counts = 0;
long prev_pos2_counts = 0;
unsigned long last_time_ms = 0;
float desired_speed[2] = {0, 0};
float actual_speed[2] = {0, 0};
float desired_pos[2] = {0, 0};
float actual_pos[2] = {0, 0};
float integral_error[2] = {0, 0};
float pos_error[2] = {0, 0};
float error[2] = {0, 0};
float Voltage[2] = {0, 0};
unsigned int PWM[2] = {0, 0};

// ---------------- Odometry ----------------
float robot_x = 0.0;
float robot_y = 0.0;
float robot_phi = 0.0;
float prev_odom_right = 0.0;
float prev_odom_left = 0.0;
bool odom_initialized = false;
constexpr unsigned long POSE_STEP_MS = 20;
constexpr byte POSE_HISTORY_LEN = 24;
Pose pose_hist[POSE_HISTORY_LEN];
byte pose_head = 0;
byte pose_count = 0;
unsigned long last_pose_ms = 0;

// ---------------- Moves ----------------
ControlMode control_mode = CTRL_OFF;
MoveType move_type = MOVE_NONE;
unsigned long move_start_ms = 0;
unsigned long move_timeout_ms = 0;
int settled_samples = 0;
bool move_failed = false;

// ---------------- State machine ----------------
State state = ST_STARTUP;
unsigned long trial_start_ms = 0;
unsigned long state_start_ms = 0;
unsigned long first_move_ms = 0;
bool has_moved = false;
bool vision_alive = false;
unsigned long last_packet_ms = 0;
unsigned long last_warn_ms = 0;
unsigned long last_i2c_restart_ms = 0;
unsigned int i2c_restarts = 0;
float pending_drive_in = 0.0;   // drive to start when the current turn finishes (0 = look instead)

// current look
byte look_seen = 0;
byte look_missed = 0;
float look_angle_sum = 0.0;
float look_range_sum = 0.0;
float look_mx_sum = 0.0;
float look_my_sum = 0.0;
byte look_left = 0;
byte look_right = 0;
byte alignment_turns = 0;
// why cards seen during the current look were not used (printed when a look comes up empty)
byte rej_range = 0, rej_visited = 0, rej_far = 0;
byte look_pkts = 0, look_pkts_cards = 0;  // packets during the look, and how many had a marker
byte still_samples = 0;                   // 10 ms samples in a row with no encoder movement
float rej_far_in = 0.0;

// current target (odometry frame)
bool target_valid = false;
float target_x = 0.0;
float target_y = 0.0;
byte far_left = 0, far_right = 0;    // arrow votes from looks
byte near_left = 0, near_right = 0;  // arrow votes from the end of the drive and at the marker
float near_yaw_sum = 0.0;            // card yaw readings from close up
byte near_yaw_n = 0;
byte near_frames = 0;                // close frames of the marker we are driving to (arrow or not)
float near_tx_sum = 0.0;             // marker position from close-up frames during the drive
float near_ty_sum = 0.0;
byte near_pos_n = 0;

// path progress
byte markers_reached = 0;
float visited_x[MAX_MARKERS];
float visited_y[MAX_MARKERS];
unsigned long reach_ms[MAX_MARKERS];
SearchPhase search_phase = SP_NONE;
int sweep_sign = 1;            // which way to peek first after an arrow turn
float search_rot_deg = 0.0;    // search rotation since the last marker was found
float search_total_deg = 0.0;  // all search rotation this run
byte first_search_laps = 0;


// ---------------- Function declarations ----------------
float wrapAngle(float angle);
float clampf(float v, float lo, float hi);
float rampTo(float current, float target, float step);
void encoder1ISR();
void encoder2ISR();
long MyEnc();
long MyEnc2();
long wheelCounts(int i);
void receiveEvent(int numBytes);
void readWheels(float dt);
void updateOdometry();
void recordPose(unsigned long now);
Pose poseAt(unsigned long now, unsigned long age_ms);
void holdPosition();
void motorsOff();
void markMoving(unsigned long now);
void startMove(MoveType type, float dthetaR, float dthetaL, unsigned long now);
void startTurn(float angle_rad, unsigned long now);
void startDrive(float dist_in, unsigned long now);
bool updateMoveStatus(unsigned long now);
void applySpeedLoop(int i, float speed_setpoint, float ff_volts);
void runPositionControl(float dt);
bool pollFrame(Frame &f);
void markerWorld(const Pose &p, const Detection &d, float &mx, float &my);
bool isVisited(float mx, float my);
int pickTarget(const Frame &f, const Pose &p);
void handleFrame(const Frame &f, unsigned long now);
void countNear(const Frame &f, unsigned long now);
void refineDrive();
byte decideArrow(bool final_call);
void setState(State s, unsigned long now);
void startRun(unsigned long now);
void beginLook(unsigned long now);
void targetFound(unsigned long now);
void targetNotSeen(unsigned long now);
void searchStep(unsigned long now);
void turnFor(float angle_deg, float drive_after_in, unsigned long now);
void startLegDrive(float dist_in, unsigned long now);
void arriveAtMarker(unsigned long now);
void startArrowTurn(byte dir, unsigned long now);
void finishRun(unsigned long now, bool fault);
void runStateMachine(unsigned long now, bool move_finished);

// ---------------- Helpers ----------------
float wrapAngle(float angle) {
  while (angle > PI) angle -= 2.0 * PI;
  while (angle < -PI) angle += 2.0 * PI;
  return angle;
}
float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}
// limits how fast a command speeds up, slowing down is not limited
float rampTo(float current, float target, float step) {
  if (target * current < 0.0) current = 0.0;
  if (fabs(target) <= fabs(current)) return target;
  return clampf(target, current - step, current + step);
}

// ---------------- Encoders and I2C ----------------
void encoder1ISR() {
  int thisA = digitalRead(Apin);
  int thisB = digitalRead(Bpin);
  if (thisA == thisB) {
    rotation_count += 2;
  } else {
    rotation_count -= 2;
  }
}
void encoder2ISR() {
  int thisC = digitalRead(Cpin);
  int thisD = digitalRead(Dpin);
  if (thisC == thisD) {
    rotation_count2 -= 2;
  } else {
    rotation_count2 += 2;
  }
}
long MyEnc() {
  long count;
  int thisA = digitalRead(Apin);
  int thisB = digitalRead(Bpin);
  noInterrupts();
  count = rotation_count;
  interrupts();
  if (thisA != thisB) count = count + 1;
  return count;
}
long MyEnc2() {
  long count;
  int thisC = digitalRead(Cpin);
  int thisD = digitalRead(Dpin);
  noInterrupts();
  count = rotation_count2;
  interrupts();
  if (thisC != thisD) count = count + 1;
  return count;
}
long wheelCounts(int i) {
  return ENCODER_DIR[i] * (i == 0 ? MyEnc() : MyEnc2());
}
// Runs as an interrupt: only copy the bytes. pollFrame() decodes them in the loop.
void receiveEvent(int numBytes) {
  if (Wire.available() > 0) {
    byte cmd = Wire.read();
    if (cmd == CMD_FRAME && numBytes >= 1 + PACKET_DATA_LEN) {
      for (byte i = 0; i < PACKET_DATA_LEN; i++) rx_buf[i] = Wire.read();
      new_frame = true;
    } else {
      rx_bad++;
    }
  }
  while (Wire.available() > 0) Wire.read();
}

// ---------------- Odometry ----------------
void readWheels(float dt) {
  long pos1_counts = wheelCounts(0);
  long pos2_counts = wheelCounts(1);
  actual_pos[0] = 2.0 * PI * (float)pos1_counts / COUNTS_PER_REV;
  actual_pos[1] = 2.0 * PI * (float)pos2_counts / COUNTS_PER_REV;
  actual_speed[0] = 2.0 * PI * (float)(pos1_counts - prev_pos1_counts) / (COUNTS_PER_REV * dt);
  actual_speed[1] = 2.0 * PI * (float)(pos2_counts - prev_pos2_counts) / (COUNTS_PER_REV * dt);
  prev_pos1_counts = pos1_counts;
  prev_pos2_counts = pos2_counts;
}
void updateOdometry() {
  float thetaR = actual_pos[RIGHT_IDX];
  float thetaL = actual_pos[LEFT_IDX];
  if (!odom_initialized) {
    prev_odom_right = thetaR;
    prev_odom_left = thetaL;
    odom_initialized = true;
    return;
  }
  float dsR = R_RIGHT_IN * (thetaR - prev_odom_right);
  float dsL = R_LEFT_IN * (thetaL - prev_odom_left);
  prev_odom_right = thetaR;
  prev_odom_left = thetaL;
  float ds = (dsR + dsL) / 2.0;
  float dphi = (dsR - dsL) / BASE_EFF_IN;
  robot_x += ds * cos(robot_phi + dphi / 2.0);
  robot_y += ds * sin(robot_phi + dphi / 2.0);
  robot_phi = wrapAngle(robot_phi + dphi);
}
void recordPose(unsigned long now) {
  if (pose_count > 0 && now - last_pose_ms < POSE_STEP_MS) return;
  last_pose_ms = now;
  pose_head = (pose_head + 1) % POSE_HISTORY_LEN;
  pose_hist[pose_head].x = robot_x;
  pose_hist[pose_head].y = robot_y;
  pose_hist[pose_head].phi = robot_phi;
  if (pose_count < POSE_HISTORY_LEN) pose_count++;
}
// robot pose from age_ms ago (a camera frame is already old when it arrives)
Pose poseAt(unsigned long now, unsigned long age_ms) {
  Pose p = {robot_x, robot_y, robot_phi};
  if (pose_count == 0) return p;
  unsigned long since_last = now - last_pose_ms;
  unsigned long back = (age_ms > since_last) ? (age_ms - since_last + POSE_STEP_MS / 2) / POSE_STEP_MS : 0;
  if (back >= pose_count) back = pose_count - 1;
  byte idx = (pose_head + POSE_HISTORY_LEN - (byte)back) % POSE_HISTORY_LEN;
  return pose_hist[idx];
}

// ---------------- Motion and wheel control ----------------
void holdPosition() {
  for (int i = 0; i < 2; i++) {
    desired_pos[i] = actual_pos[i];
    integral_error[i] = 0.0;
    desired_speed[i] = 0.0;
  }
  move_type = MOVE_NONE;
  settled_samples = 0;
  control_mode = CTRL_POSITION;
}
void motorsOff() {
  PWM[0] = PWM[1] = 0;
  analogWrite(pwmPin[0], 0);
  analogWrite(pwmPin[1], 0);
  desired_speed[0] = 0.0;
  desired_speed[1] = 0.0;
}
void markMoving(unsigned long now) {
  if (!has_moved) {
    has_moved = true;
    first_move_ms = now;
  }
}
void startMove(MoveType type, float dthetaR, float dthetaL, unsigned long now) {
  desired_pos[RIGHT_IDX] = actual_pos[RIGHT_IDX] + dthetaR;
  desired_pos[LEFT_IDX] = actual_pos[LEFT_IDX] + dthetaL;
  integral_error[0] = 0.0;
  integral_error[1] = 0.0;
  desired_speed[0] = 0.0;  // start the speed ramp from rest, not from the hold's last value
  desired_speed[1] = 0.0;
  control_mode = CTRL_POSITION;
  move_type = type;
  move_start_ms = now;
  move_failed = false;
  settled_samples = 0;
  markMoving(now);
  float max_speed = (type == MOVE_TURN) ? TURN_MAX_WHEEL_SPEED : DRIVE_MAX_WHEEL_SPEED;
  if (max_speed > 3.0) max_speed = 3.0;  // timeout assumes the old top speed, in case the motors can't keep up
  float largest = fabs(dthetaR) > fabs(dthetaL) ? fabs(dthetaR) : fabs(dthetaL);
  move_timeout_ms = 1500UL + (unsigned long)(2000.0 * largest / max_speed);
}
// in-place turn, positive = left
void startTurn(float angle_rad, unsigned long now) {
  float dthetaR = TURN_TRIM * (WHEEL_BASE_IN * angle_rad) / (2.0 * WHEEL_RADIUS_IN);
  startMove(MOVE_TURN, dthetaR, -dthetaR, now);
}
void startDrive(float dist_in, unsigned long now) {
  startMove(MOVE_DRIVE,
            RIGHT_TRIM * dist_in / WHEEL_RADIUS_IN,
            LEFT_TRIM * dist_in / WHEEL_RADIUS_IN,
            now);
}
// true once both wheels are on target and still (or the move timed out)
bool updateMoveStatus(unsigned long now) {
  if (control_mode != CTRL_POSITION || move_type == MOVE_NONE) return false;
  bool position_ok =
      fabs(desired_pos[RIGHT_IDX] - actual_pos[RIGHT_IDX]) < POS_TOL_RAD &&
      fabs(desired_pos[LEFT_IDX] - actual_pos[LEFT_IDX]) < POS_TOL_RAD;
  bool speed_ok =
      fabs(actual_speed[RIGHT_IDX]) < SPEED_TOL_RAD_S &&
      fabs(actual_speed[LEFT_IDX]) < SPEED_TOL_RAD_S;
  if (position_ok && speed_ok) {
    settled_samples++;
  } else {
    settled_samples = 0;
  }
  unsigned long elapsed = now - move_start_ms;
  bool timed_out = (elapsed > move_timeout_ms && speed_ok) || elapsed > 2 * move_timeout_ms;
  if (settled_samples >= SETTLE_SAMPLES || timed_out) {
    if (settled_samples < SETTLE_SAMPLES) {
      move_failed = true;
      Serial.println(F("WARNING: move timed out"));
    }
    move_type = MOVE_NONE;
    settled_samples = 0;
    return true;
  }
  return false;
}
void applySpeedLoop(int i, float speed_setpoint, float ff_volts) {
  error[i] = speed_setpoint - actual_speed[i];
  Voltage[i] = clampf(Kp * error[i] + ff_volts, -Battery_Voltage, Battery_Voltage);
  if (Voltage[i] * MOTOR_DIR[i] >= 0.0) {
    digitalWrite(signPin[i], HIGH);
  } else {
    digitalWrite(signPin[i], LOW);
  }
  PWM[i] = (unsigned int)(255.0 * fabs(Voltage[i]) / Battery_Voltage);
  if (PWM[i] > 255) PWM[i] = 255;
  analogWrite(pwmPin[i], PWM[i]);
}
void runPositionControl(float dt) {
  float max_speed = (move_type == MOVE_DRIVE) ? DRIVE_MAX_WHEEL_SPEED : TURN_MAX_WHEEL_SPEED;
  float accel_step = MAX_WHEEL_ACCEL * dt;
  float eR = desired_pos[RIGHT_IDX] - actual_pos[RIGHT_IDX];
  float eL = desired_pos[LEFT_IDX] - actual_pos[LEFT_IDX];
  float sync_adj[2] = {0.0, 0.0};
  if (move_type == MOVE_DRIVE) {
    float c = K_SYNC * (eR / RIGHT_TRIM - eL / LEFT_TRIM);
    sync_adj[RIGHT_IDX] = c;
    sync_adj[LEFT_IDX] = -c;
  } else if (move_type == MOVE_TURN) {
    float c = K_SYNC * (eR + eL);
    sync_adj[RIGHT_IDX] = c;
    sync_adj[LEFT_IDX] = c;
  }
  for (int i = 0; i < 2; i++) {
    pos_error[i] = desired_pos[i] - actual_pos[i];
    integral_error[i] += pos_error[i] * dt;
    integral_error[i] = clampf(integral_error[i], -INTEGRAL_LIMIT, INTEGRAL_LIMIT);
    float cmd = Kp_pos * pos_error[i] + Ki_pos * integral_error[i];
    cmd = clampf(cmd, -max_speed, max_speed);
    // braking curve: never faster than the speed that can still stop in the distance left
    float brake_cap = sqrt(2.0 * MAX_WHEEL_DECEL * fabs(pos_error[i]));
    if (cmd > brake_cap) cmd = brake_cap;
    if (cmd < -brake_cap) cmd = -brake_cap;
    desired_speed[i] = rampTo(desired_speed[i], cmd, accel_step);
    float assist_volts = 0.0;
    if (move_type == MOVE_TURN &&
        fabs(pos_error[i]) > POS_TOL_RAD &&
        fabs(actual_speed[i]) < 0.10) {
      const float TURN_ASSIST_VOLTS = 0.3;
      assist_volts = pos_error[i] > 0.0 ? TURN_ASSIST_VOLTS : -TURN_ASSIST_VOLTS;
    }
    applySpeedLoop(i, desired_speed[i] + sync_adj[i], assist_volts);
  }
}

// ---------------- Camera data ----------------
bool pollFrame(Frame &f) {
  if (!new_frame) return false;
  byte b[PACKET_DATA_LEN];
  noInterrupts();
  for (byte i = 0; i < PACKET_DATA_LEN; i++) b[i] = rx_buf[i];
  new_frame = false;
  interrupts();
  f.seq = b[0];
  f.count = b[1] > MAX_DET ? MAX_DET : b[1];
  for (byte k = 0; k < f.count; k++) {
    const byte *p = b + 2 + BYTES_PER_DET * k;
    int16_t a = (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
    uint16_t d = (uint16_t)p[2] | ((uint16_t)p[3] << 8);
    f.det[k].angle_deg = a / 100.0;
    f.det[k].range_in = d / 10.0;
    f.det[k].arrow = (p[4] == ARROW_LEFT || p[4] == ARROW_RIGHT) ? p[4] : ARROW_UNKNOWN;
    int8_t y = (int8_t)p[5];
    f.det[k].yaw_ok = (y != YAW_UNKNOWN);
    f.det[k].yaw_deg = y;
  }
  return true;
}
// marker position in the odometry frame, seen from pose p
void markerWorld(const Pose &p, const Detection &d, float &mx, float &my) {
  float c = cos(p.phi);
  float s = sin(p.phi);
  float cam_x = p.x + CAMERA_X_IN * c - CAMERA_Y_IN * s;
  float cam_y = p.y + CAMERA_X_IN * s + CAMERA_Y_IN * c;
  float ray = p.phi + d.angle_deg * DEG2RAD;
  mx = cam_x + d.range_in * cos(ray);
  my = cam_y + d.range_in * sin(ray);
}
// only the last two markers reached can be near the next one (all others are > 5 ft away
// by the course rules), and older positions carry more odometry drift, so skip them
bool isVisited(float mx, float my) {
  byte first = markers_reached > 2 ? markers_reached - 2 : 0;
  for (byte i = first; i < markers_reached; i++) {
    float dx = mx - visited_x[i];
    float dy = my - visited_y[i];
    if (dx * dx + dy * dy < VISITED_RADIUS_IN * VISITED_RADIUS_IN) return true;
  }
  return false;
}
// the next marker on the path in this frame. Marker 1: the closest card in range.
// Later: of the cards within 5 ft of the marker just left (and not one of the last two
// reached), the one nearest that marker. The rule promises the next card is the only
// one under 5 ft from it, so this ranks by the rule itself, and a range bias moves
// every candidate the same way.
int pickTarget(const Frame &f, const Pose &p) {
  float max_range = NEXT_MAX_RANGE_IN;
  if (markers_reached == 0) {
    max_range = FIRST_MAX_RANGE_IN;
    if (first_search_laps > 0) max_range *= FIRST_RANGE_RELAX;
  }
  int best = -1;
  float best_d2 = NEXT_MAX_FROM_LAST_IN * NEXT_MAX_FROM_LAST_IN;
  for (byte k = 0; k < f.count; k++) {
    if (f.det[k].range_in > max_range) {
      if (rej_range < 255) rej_range++;
      continue;
    }
    float mx, my;
    markerWorld(p, f.det[k], mx, my);
    if (isVisited(mx, my)) {
      if (rej_visited < 255) rej_visited++;
      continue;
    }
    if (markers_reached == 0) return k;  // closest first
    float dx = mx - visited_x[markers_reached - 1];
    float dy = my - visited_y[markers_reached - 1];
    float d2 = dx * dx + dy * dy;
    if (d2 > NEXT_MAX_FROM_LAST_IN * NEXT_MAX_FROM_LAST_IN) {
      if (rej_far < 255) rej_far++;
      rej_far_in = sqrt(d2);
    }
    if (d2 <= best_d2) {
      best_d2 = d2;
      best = k;
    }
  }
  return best;
}
// arrow votes and card yaw from the marker we are driving to, once it is close
void countNear(const Frame &f, unsigned long now) {
  if (!target_valid) return;
  Pose p = poseAt(now, VISION_LATENCY_MS);
  float near_max = ARROW_NEAR_RANGE_IN;
  if (REFINE_RANGE_IN > near_max) near_max = REFINE_RANGE_IN;
  if (YAW_MAX_RANGE_IN > near_max) near_max = YAW_MAX_RANGE_IN;
  for (byte k = 0; k < f.count; k++) {
    if (f.det[k].range_in > near_max) break;  // closest first
    float mx, my;
    markerWorld(p, f.det[k], mx, my);
    float dx = mx - target_x;
    float dy = my - target_y;
    if (dx * dx + dy * dy > ASSOC_RADIUS_IN * ASSOC_RADIUS_IN) continue;
    if (f.det[k].range_in <= ARROW_NEAR_RANGE_IN) {
      if (near_frames < 255) near_frames++;
      if (f.det[k].arrow == ARROW_LEFT && near_left < 255) near_left++;
      if (f.det[k].arrow == ARROW_RIGHT && near_right < 255) near_right++;
    }
    if (f.det[k].yaw_ok && f.det[k].range_in <= YAW_MAX_RANGE_IN && near_yaw_n < 255) {
      near_yaw_sum += f.det[k].yaw_deg;
      near_yaw_n++;
    }
    if (REFINE_ON_APPROACH && state == ST_DRIVE && f.det[k].range_in <= REFINE_RANGE_IN &&
        near_pos_n < 255) {
      near_tx_sum += mx;
      near_ty_sum += my;
      near_pos_n++;
      if (near_pos_n == REFINE_FRAMES || near_pos_n == 2 * REFINE_FRAMES) refineDrive();
    }
    return;
  }
}
void handleFrame(const Frame &f, unsigned long now) {
  if (state == ST_DRIVE || state == ST_AT_MARKER) {
    countNear(f, now);
    return;
  }
  if (state != ST_LOOK || now - state_start_ms < LOOK_SETTLE_MS) return;
  Pose p = poseAt(now, VISION_LATENCY_MS);  // standing still, so this is the current pose
  if (look_pkts < 255) look_pkts++;
  if (f.count > 0 && look_pkts_cards < 255) look_pkts_cards++;
  int k = pickTarget(f, p);
  if (k < 0) {
    if (look_missed < 255) look_missed++;
    return;
  }
  const Detection &d = f.det[k];
  float mx, my;
  markerWorld(p, d, mx, my);
  if (look_seen > 0) {
    // a different marker than the frames so far: start the average over
    float dx = mx - look_mx_sum / look_seen;
    float dy = my - look_my_sum / look_seen;
    if (dx * dx + dy * dy > ASSOC_RADIUS_IN * ASSOC_RADIUS_IN) {
      look_seen = 0;
      look_angle_sum = look_range_sum = look_mx_sum = look_my_sum = 0.0;
      look_left = look_right = 0;
    }
  }
  look_seen++;
  look_angle_sum += d.angle_deg;
  look_range_sum += d.range_in;
  look_mx_sum += mx;
  look_my_sum += my;
  if (d.range_in <= ARROW_FAR_MAX_RANGE_IN) {
    if (d.arrow == ARROW_LEFT && look_left < 255) look_left++;
    if (d.arrow == ARROW_RIGHT && look_right < 255) look_right++;
  }
}
// move the end of the current drive so the axle stops STANDOFF_IN from the
// close-up estimate of the marker (the drive stays a straight line)
void refineDrive() {
  float tx = near_tx_sum / near_pos_n;
  float ty = near_ty_sum / near_pos_n;
  float c = cos(robot_phi);
  float s = sin(robot_phi);
  float dx = tx - robot_x;
  float dy = ty - robot_y;
  float fwd = dx * c + dy * s;
  float lat = -dx * s + dy * c;
  float stop = (fabs(lat) < STANDOFF_IN) ? fwd - sqrt(STANDOFF_IN * STANDOFF_IN - lat * lat) : fwd;
  if (stop < 0.0) stop = 0.0;
  float remaining = ((desired_pos[RIGHT_IDX] - actual_pos[RIGHT_IDX]) * WHEEL_RADIUS_IN / RIGHT_TRIM +
                     (desired_pos[LEFT_IDX] - actual_pos[LEFT_IDX]) * WHEEL_RADIUS_IN / LEFT_TRIM) / 2.0;
  float change = stop - remaining;
  Serial.print(F("Re-aim from close range: "));
  Serial.print(change, 2);
  Serial.println(F(" in"));
  if (fabs(change) > REFINE_MAX_CHANGE_IN) return;
  desired_pos[RIGHT_IDX] += RIGHT_TRIM * change / WHEEL_RADIUS_IN;
  desired_pos[LEFT_IDX] += LEFT_TRIM * change / WHEEL_RADIUS_IN;
  target_x = tx;  // better estimate, also used as the visited position
  target_y = ty;
}
// LEFT/RIGHT once the votes agree; on the final call, also weigh the votes from the approach
byte decideArrow(bool final_call) {
  int lead = (int)near_left - (int)near_right;
  if (lead >= ARROW_NEAR_LEAD) return ARROW_LEFT;
  if (-lead >= ARROW_NEAR_LEAD) return ARROW_RIGHT;
  if (!final_call) return ARROW_UNKNOWN;
  int L = 2 * near_left + far_left;
  int R = 2 * near_right + far_right;
  if (L >= 3 && L > 2 * R) return ARROW_LEFT;
  if (R >= 3 && R > 2 * L) return ARROW_RIGHT;
  return ARROW_UNKNOWN;
}

// ---------------- State machine ----------------
void setState(State s, unsigned long now) {
  state = s;
  state_start_ms = now;
  Serial.print(F("t="));
  Serial.print((now - trial_start_ms) / 1000.0, 2);
  Serial.print(F(" s  state "));
  Serial.println((int)s);
}
void startRun(unsigned long now) {
  robot_x = robot_y = robot_phi = 0.0;
  odom_initialized = false;
  pose_count = 0;
  target_valid = false;
  markers_reached = 0;
  search_phase = SP_NONE;
  search_rot_deg = search_total_deg = 0.0;
  first_search_laps = 0;
  alignment_turns = 0;
  far_left = far_right = near_left = near_right = 0;
  near_yaw_sum = 0.0;
  near_yaw_n = 0;
  near_frames = 0;
  Serial.println(F("Pi frames arriving, starting run"));
  beginLook(now);
}
void beginLook(unsigned long now) {
  holdPosition();
  look_seen = look_missed = 0;
  look_angle_sum = look_range_sum = look_mx_sum = look_my_sum = 0.0;
  look_left = look_right = 0;
  rej_range = rej_visited = rej_far = 0;
  look_pkts = look_pkts_cards = 0;
  setState(ST_LOOK, now);
}
// turn in place; afterwards drive drive_after_in (if > 0) or look again
void turnFor(float angle_deg, float drive_after_in, unsigned long now) {
  pending_drive_in = drive_after_in;
  startTurn(angle_deg * DEG2RAD, now);
  setState(ST_TURN, now);
}
void startLegDrive(float dist_in, unsigned long now) {
  pending_drive_in = 0.0;
  near_tx_sum = near_ty_sum = 0.0;
  near_pos_n = 0;
  Serial.print(F("Drive (in): "));
  Serial.println(dist_in, 1);
  startDrive(dist_in, now);
  setState(ST_DRIVE, now);
}
// a look found the next marker
void targetFound(unsigned long now) {
  float a = look_angle_sum / look_seen;
  float r = look_range_sum / look_seen;
  float mx = look_mx_sum / look_seen;
  float my = look_my_sum / look_seen;
  // keep the arrow votes only if this is the same marker as the last look
  if (target_valid) {
    float dx = mx - target_x;
    float dy = my - target_y;
    if (dx * dx + dy * dy > ASSOC_RADIUS_IN * ASSOC_RADIUS_IN) far_left = far_right = 0;
  } else {
    far_left = far_right = 0;
  }
  far_left = (far_left + look_left > 255) ? 255 : far_left + look_left;
  far_right = (far_right + look_right > 255) ? 255 : far_right + look_right;
  target_x = mx;
  target_y = my;
  target_valid = true;
  search_phase = SP_NONE;
  search_rot_deg = 0.0;

  // marker relative to the axle (the robot turns about the axle, not the camera)
  float fwd = r * cos(a * DEG2RAD) + CAMERA_X_IN;
  float lat = r * sin(a * DEG2RAD) + CAMERA_Y_IN;
  float turn_deg = atan2(lat, fwd) / DEG2RAD;
  float dist = sqrt(fwd * fwd + lat * lat) - STANDOFF_IN;
  Serial.print(F("Marker: cam "));
  Serial.print(a, 1);
  Serial.print(F(" deg "));
  Serial.print(r, 1);
  Serial.print(F(" in, axle turn "));
  Serial.print(turn_deg, 1);
  Serial.print(F(" deg, drive "));
  Serial.print(dist, 1);
  if (markers_reached > 0) {
    float ldx = mx - visited_x[markers_reached - 1];
    float ldy = my - visited_y[markers_reached - 1];
    Serial.print(F(" in, from last marker "));
    Serial.print(sqrt(ldx * ldx + ldy * ldy), 1);
  }
  Serial.print(F(" in, arrow votes L/R "));
  Serial.print(far_left);
  Serial.print('/');
  Serial.println(far_right);

  if (dist <= 0.5) {
    arriveAtMarker(now);
  } else if (fabs(turn_deg) <= ALIGN_TOL_DEG || alignment_turns >= MAX_ALIGNMENT_TURNS) {
    alignment_turns = 0;
    startLegDrive(dist, now);
  } else if (fabs(turn_deg) <= SKIP_RELOOK_DEG) {
    alignment_turns = 0;
    turnFor(turn_deg, dist, now);
  } else {
    alignment_turns++;
    turnFor(turn_deg, 0.0, now);
  }
}
// a look came up empty
void targetNotSeen(unsigned long now) {
  alignment_turns = 0;
  Serial.print(F("Look found nothing: "));
  Serial.print(look_pkts);
  Serial.print(F(" packets from the Pi, "));
  Serial.print(look_pkts_cards);
  Serial.println(F(" with a marker"));
  if (rej_range || rej_visited || rej_far) {
    Serial.print(F("Cards seen but not used: "));
    Serial.print(rej_range);
    Serial.print(F(" out of camera range, "));
    Serial.print(rej_visited);
    Serial.print(F(" already reached, "));
    Serial.print(rej_far);
    Serial.print(F(" too far from last marker"));
    if (rej_far) {
      Serial.print(F(" (last one "));
      Serial.print(rej_far_in, 1);
      Serial.print(F(" in, limit "));
      Serial.print(NEXT_MAX_FROM_LAST_IN, 0);
      Serial.print(')');
    }
    Serial.println();
  }
  if (markers_reached > 0 && search_phase == SP_AFTER_ARROW) {
    search_phase = SP_SWEEP1;
    Serial.println(F("Not in view after arrow turn, sweep 1"));
    turnFor(sweep_sign * SWEEP_DEG, 0.0, now);
  } else if (markers_reached > 0 && search_phase == SP_SWEEP1) {
    search_phase = SP_SWEEP2;
    Serial.println(F("Sweep 2"));
    turnFor(-sweep_sign * 2.0 * SWEEP_DEG, 0.0, now);
  } else {
    searchStep(now);
  }
}
void searchStep(unsigned long now) {
  if (search_rot_deg >= SEARCH_BUDGET_DEG) {
    if (markers_reached > 0) {
      Serial.println(F("Full search found nothing in range: end of path"));
      finishRun(now, false);
      return;
    }
    first_search_laps++;
    search_rot_deg = 0.0;
    if (first_search_laps >= FIRST_SEARCH_LAPS) {
      Serial.println(F("First marker not found"));
      finishRun(now, true);
      return;
    }
    Serial.println(F("First lap empty, widening range"));
  }
  search_phase = SP_SEARCH;
  search_rot_deg += SEARCH_STEP_DEG;
  search_total_deg += SEARCH_STEP_DEG;
  turnFor(SEARCH_DIR * SEARCH_STEP_DEG, 0.0, now);
}
void arriveAtMarker(unsigned long now) {
  if (markers_reached < MAX_MARKERS) {
    visited_x[markers_reached] = target_x;
    visited_y[markers_reached] = target_y;
    reach_ms[markers_reached] = now;
    markers_reached++;
  }
  Serial.print(F("MARKER "));
  Serial.print(markers_reached);
  Serial.print(F(" reached, t since first move = "));
  Serial.print(has_moved ? (now - first_move_ms) / 1000.0 : 0.0, 2);
  Serial.println(F(" s"));
  if (!TURN_AT_MARKERS || markers_reached >= MAX_MARKERS) {
    finishRun(now, false);
    return;
  }
  holdPosition();
  still_samples = 0;
  setState(ST_AT_MARKER, now);
}
void startArrowTurn(byte dir, unsigned long now) {
  bool guessed = (dir == ARROW_UNKNOWN);
  Serial.print(F("Arrow votes near L/R "));
  Serial.print(near_left);
  Serial.print('/');
  Serial.print(near_right);
  Serial.print(F(" far L/R "));
  Serial.print(far_left);
  Serial.print('/');
  Serial.println(far_right);
  // The last marker has no arrow. Real arrows were read in nearly every close frame, so a
  // marker seen in several close frames with (almost) no arrow reads is the end of the
  // path, as long as enough markers are done (the path has 5 to 8). Otherwise a missing
  // arrow is more likely a misread: turn and search.
  int reads = near_left + near_right;
  bool arrowless = near_frames >= NO_ARROW_MIN_FRAMES && reads <= NO_ARROW_MAX_READS &&
                   reads * 4 <= near_frames;
  Serial.print(F("Arrow reads "));
  Serial.print(reads);
  Serial.print(F(" in "));
  Serial.print(near_frames);
  Serial.println(F(" close frames"));
  // After 5+ markers, a marker whose arrow can't be decided is the end too (the path's
  // last marker has no arrow; real arrows get several clear reads on the approach).
  bool path_long_enough = markers_reached >= MIN_PATH_MARKERS;
  if ((guessed && (STOP_IF_NO_ARROW || path_long_enough)) || (arrowless && path_long_enough)) {
    Serial.print(F("No arrow on marker "));
    Serial.print(markers_reached);
    Serial.println(F(": end of path"));
    finishRun(now, false);
    return;
  }
  if (guessed) dir = ARROW_FALLBACK;
  Serial.print(guessed ? F("NO ARROW, fallback ") : F("Arrow "));
  Serial.println(dir == ARROW_LEFT ? F("LEFT") : F("RIGHT"));
  // The arrow is relative to the card, and the robot rarely arrives square to it.
  // Card yaw = how far the card's facing is from our heading, so add it to the turn.
  float turn = (dir == ARROW_LEFT) ? ARROW_TURN_DEG : -ARROW_TURN_DEG;
  float yaw_used = 0.0;
  if (USE_CARD_YAW && near_yaw_n >= YAW_MIN_FRAMES) {
    float yaw = near_yaw_sum / near_yaw_n;
    Serial.print(F("Card yaw (deg): "));
    Serial.println(yaw, 1);
    if (fabs(yaw) <= YAW_MAX_CORR_DEG) yaw_used = yaw;
  }
  turn += yaw_used;
  Serial.print(F("Arrow turn (deg, + = CCW): "));
  Serial.println(turn, 1);
  // after a left turn the marker we just left is on our right, so peek right first
  sweep_sign = (dir == ARROW_LEFT) ? -1 : 1;
  search_phase = SP_AFTER_ARROW;
  search_rot_deg = 0.0;
  alignment_turns = 0;
  target_valid = false;
  far_left = far_right = near_left = near_right = 0;
  near_yaw_sum = 0.0;
  near_yaw_n = 0;
  near_frames = 0;
  turnFor(turn, 0.0, now);
}
void finishRun(unsigned long now, bool fault) {
  motorsOff();
  control_mode = CTRL_OFF;
  setState(fault ? ST_FAULT : ST_DONE, now);
  Serial.println(fault ? F("FAULT: stopped, reset to retry") : F("DONE"));
  Serial.print(F("Markers reached: "));
  Serial.println(markers_reached);
  for (byte i = 0; i < markers_reached; i++) {
    Serial.print(F("  marker "));
    Serial.print(i + 1);
    Serial.print(F(" at "));
    Serial.print(has_moved ? (reach_ms[i] - first_move_ms) / 1000.0 : 0.0, 2);
    Serial.println(F(" s"));
  }
  Serial.print(F("Search rotation (deg): "));
  Serial.println(search_total_deg, 0);
  Serial.print(F("Bad I2C packets: "));
  Serial.println(rx_bad);
  Serial.print(F("I2C restarts: "));
  Serial.println(i2c_restarts);
}
void runStateMachine(unsigned long now, bool move_finished) {
  if (move_finished && move_failed && FAULT_ON_MOVE_TIMEOUT) {
    finishRun(now, true);
    return;
  }
  switch (state) {
    case ST_STARTUP:
      if (vision_alive) startRun(now);
      break;
    case ST_LOOK:
      if (look_seen >= LOOK_FRAMES ||
          (look_seen >= 2 && look_seen + look_missed >= LOOK_MAX_FRAMES)) {
        targetFound(now);
      } else if (look_seen + look_missed >= LOOK_MAX_FRAMES ||
                 (look_pkts >= LOOK_EMPTY_FRAMES && look_pkts_cards == 0)) {
        targetNotSeen(now);
      } else if (now - last_packet_ms > NO_PACKET_WARN_MS && now - last_warn_ms > NO_PACKET_WARN_MS) {
        last_warn_ms = now;
        Serial.println(F("Waiting: no packets from the Pi"));
      }
      break;
    case ST_TURN:
      if (move_finished) {
        if (pending_drive_in > 0.0) startLegDrive(pending_drive_in, now);
        else beginLook(now);
      }
      break;
    case ST_DRIVE:
      if (move_finished) arriveAtMarker(now);
      break;
    case ST_AT_MARKER: {
      // The drive ends once the wheels are slow, not stopped. Turning while still
      // rolling makes the wheels fight for a moment (a kick the wrong way), so wait
      // until neither encoder has moved for STILL_SAMPLES_NEEDED samples.
      if (actual_speed[0] == 0.0 && actual_speed[1] == 0.0) {
        if (still_samples < 255) still_samples++;
      } else {
        still_samples = 0;
      }
      bool stopped = still_samples >= STILL_SAMPLES_NEEDED ||
                     now - state_start_ms >= ARROW_LOOK_TIMEOUT_MS;
      if (!stopped) break;
      byte dir = decideArrow(false);
      bool yaw_ready = !USE_CARD_YAW || near_yaw_n >= YAW_MIN_FRAMES ||
                       now - state_start_ms >= YAW_WAIT_MS;
      if (dir != ARROW_UNKNOWN && yaw_ready) {
        startArrowTurn(dir, now);
      } else if (now - state_start_ms >= ARROW_LOOK_TIMEOUT_MS) {
        startArrowTurn(decideArrow(true), now);
      }
      break;
    }
    case ST_DONE:
    case ST_FAULT:
      break;
  }
}

void setup() {
  pinMode(enablePin, OUTPUT);
  pinMode(signPin[0], OUTPUT);
  pinMode(signPin[1], OUTPUT);
  pinMode(pwmPin[0], OUTPUT);
  pinMode(pwmPin[1], OUTPUT);
  digitalWrite(enablePin, HIGH);
  digitalWrite(signPin[0], HIGH);
  digitalWrite(signPin[1], HIGH);
  analogWrite(pwmPin[0], 0);
  analogWrite(pwmPin[1], 0);
  Serial.begin(115200);
  Wire.begin(ARD_ADDR);
  Wire.onReceive(receiveEvent);
  pinMode(Apin, INPUT_PULLUP);
  pinMode(Bpin, INPUT_PULLUP);
  pinMode(Cpin, INPUT_PULLUP);
  pinMode(Dpin, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(Apin), encoder1ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(Cpin), encoder2ISR, CHANGE);
  prev_pos1_counts = wheelCounts(0);
  prev_pos2_counts = wheelCounts(1);
  last_time_ms = millis();
  trial_start_ms = last_time_ms;
  state_start_ms = last_time_ms;
  Serial.println(F("Final demo: waiting for the Pi"));
}
void loop() {
  unsigned long now = millis();
  if (now - last_time_ms < SAMPLE_MS) return;
  float dt = (now - last_time_ms) / 1000.0;
  last_time_ms = now;
  readWheels(dt);
  updateOdometry();
  recordPose(now);
  Frame f;
  if (pollFrame(f)) {
    vision_alive = true;
    last_packet_ms = now;
    handleFrame(f, now);
  }
  // A glitch on the bus (motor noise, a cut-off transfer) can leave the Uno's I2C
  // hardware stuck so it never hears the Pi again. Restarting it clears that.
  if (vision_alive && now - last_packet_ms > I2C_RESTART_MS &&
      now - last_i2c_restart_ms > I2C_RESTART_MS) {
    last_i2c_restart_ms = now;
    i2c_restarts++;
    Wire.end();
    Wire.begin(ARD_ADDR);
    Wire.onReceive(receiveEvent);
    Serial.print(F("I2C restarted (no packets for 1.5 s), count "));
    Serial.println(i2c_restarts);
  }
  bool move_finished = updateMoveStatus(now);
  runStateMachine(now, move_finished);
  if (control_mode == CTRL_POSITION) {
    runPositionControl(dt);
  } else {
    motorsOff();
  }
}

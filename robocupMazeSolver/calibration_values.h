// Theoretically should be in mm, update during calibration day of robocup
#define WALL_THRESHOLD       160
#define FRONT_WALL_THRESHOLD 100
#define TILE_SIZE            300
#define WALL_OFFSET          75

// Various stuff to align, also theoretically in mm
#define SETTLE_MS              100   // pause after stopping so momentum dies before a turn
#define FRONT_CENTER_DIST      75    // closest front ToF reading (mm) when the bot is centred in a tile
#define FRONT_ALIGN_TOL        10    // mm either side of FRONT_CENTER_DIST counts as "there"
#define FRONT_ALIGN_KP         1.5
#define FRONT_ALIGN_MAX_SPEED  70
#define FRONT_ALIGN_MIN_SPEED  50    // min speed below which aligning prob wont work
#define FRONT_ALIGN_TIMEOUT_MS 1500

// Squaring up to a front wall (rotate on the spot until FL and FR read the same)
#define FRONT_SENSOR_SPACING   70    // mm between FL and FR sensors, centre to centre. MEASURE THIS
#define FRONT_SQUARE_TOL       3     // mm difference between FL and FR that counts as parallel
#define FRONT_SQUARE_MAX_DIST  200   // only square if both front sensors see the wall closer than this
#define FRONT_SQUARE_MAX_DIFF  40    // bigger FL/FR difference = not one flat wall (gap/edge), skip squaring
#define FRONT_SQUARE_SAMPLES   4     // readings averaged per attempt (a new ToF reading takes ~33ms)
#define FRONT_SQUARE_MAX_TRIES 3
#define FRONT_SQUARE_SIGN      1     // if squaring makes it MORE crooked, change to -1
#define SQUARE_ANGLE_TOL       0.7   // degrees
#define SQUARE_KP              4.0
#define SQUARE_MIN_SPEED       50
#define SQUARE_MAX_SPEED       70
#define SQUARE_TIMEOUT_MS      1000

// Straight driving: the gyro holds the heading, side walls only nudge that heading.
// Tune in this order:
//   1. Set KP_LAT to 0. Tune KP_HEAD / KD_HEAD until it drives dead straight and recovers from a nudge without wobbling.
//   2. Raise KP_LAT until it re-centres within about a tile without weaving.
#define BASE_MOVE_SPEED   100
#define ALIGN_TRUST_DIST  150    // side readings above this aren't used for steering (wall ending / angled beam)
#define KP_LAT            0    // degrees of heading change per mm off-centre
#define MAX_HEADING_CORR  30.0   // most the walls can tilt the heading (deg). Higher = faster centring, more curve on bad readings
#define KP_HEAD           10.0    // motor units per degree of heading error
#define KI_HEAD           1.0
#define KD_HEAD           1   // motor units per deg/s, uses the gyro rate directly
#define I_MAX_HEAD        10.0
#define MAX_STEER         55     // keep BASE_MOVE_SPEED - MAX_STEER above the motor deadband so the inner wheel never stalls

// Gyro
#define GYRO_SCALE        1.0526 // gyro read 95% of the real angle, so 1 / 0.95
#define STILL_CONFIRM_MS  40     // motors off + encoders unchanged for this long = robot is still
#define STILL_MAX_RATE    2.0    // deg/s. Bigger than this while "still" = it's actually being rotated (e.g. picked up)
#define BIAS_WINDOW_MS    50     // average the gyro over this long while still, then update the bias
#define BIAS_MIN_SAMPLES  10     // a window needs at least this many gyro reads to count
#define BIAS_BLEND        0.1    // how much each window moves the bias (0.1 = 10% towards the new average)
#define BIAS_MAX_JUMP     0.5    // deg/s. A window this far from the current bias is ignored (real bias drifts slowly)

// Mostly perfect dont touch
#define KP_TURN 6.5
#define KI_TURN 3
#define KD_TURN 0.45

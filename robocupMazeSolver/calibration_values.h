// Theoretically should be in mm, update during calibration day of robocup
#define WALL_THRESHOLD       160
#define FRONT_WALL_THRESHOLD 100
#define TILE_SIZE            300
#define WALL_OFFSET          75

// Per-sensor ToF offsets (mm added to every raw reading).
// Squaring depends on FL and FR agreeing: hold the bot square to a wall by hand and adjust
// TOF_OFFSET_FR until FL and FR read the same. A 5mm mismatch is about a 4 degree squaring error.
#define TOF_OFFSET_FR -50
#define TOF_OFFSET_FL 0
#define TOF_OFFSET_R  0
#define TOF_OFFSET_L  -50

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
#define KP_LAT            1.5    // degrees of heading change per mm off-centre
#define MAX_HEADING_CORR  30.0   // most the walls can tilt the heading (deg). Higher = faster centring, more curve on bad readings
#define KP_HEAD           10.0   // motor units per degree of heading error
#define KI_HEAD           1.0
#define KD_HEAD           1   // motor units per deg/s, uses the gyro rate directly
#define I_MAX_HEAD        10.0
#define MAX_STEER         55    // keep BASE_MOVE_SPEED - MAX_STEER above the motor deadband so the inner wheel never stalls

// Side-wall heading reference: re-calibrates the gyro from walls while driving,
// so the heading is still right when the bot reaches an open area
#define WALL_REF_TRAVEL        200   // mm of driving beside a wall per measurement
#define WALL_REF_MIN_SAMPLES   8     // new ToF readings needed per side over that stretch
#define WALL_REF_MAX_RESIDUAL  5.0   // mm. Readings scattered more than this around a straight line = not a clean wall, skip
#define WALL_REF_MAX_DISAGREE  3.0   // deg. Left and right walls must agree this closely when both are used
#define WALL_REF_MAX_CORR      8.0   // deg. A bigger "gyro error" than this is probably a bad reading, ignore it
#define WALL_REF_BLEND         0.5   // fraction of the measured gyro error corrected each time
#define SIDE_WALL_ANGLE_SIGN   1     // if [WALLREF] corrections make the heading worse, change to -1

// Gyro
#define GYRO_SCALE        0.9868125 // gyro read 95% of the real angle, so 1 / 0.95. Refine with the 40-turn test in the .ino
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

// ---------- AS7341 floor colour sensor ----------
#define COLOUR_ATIME           9      // integration time per half-reading = (ATIME+1)*(ASTEP+1)*2.78us
#define COLOUR_ASTEP           599    //   9 / 599 = ~17ms per half, so ~35-40ms per full reading
#define COLOUR_GAIN            AS7341_GAIN_8X   // raise if readings are low, lower if white saturates
#define COLOUR_LED_MA          10     // fill LED current (4-258 mA). Fixed light = consistent readings
#define COLOUR_READ_TIMEOUT_MS 300    // a reading taking longer than this gets restarted
#define COLOUR_CONFIRM_READS   2      // extra readings (bot stopped) that must agree before the colour changes
#define COLOUR_LOG_MS          250    // stream readings over BT this often (0 = off). Use for calibration

// White reference: RAW readings with the sensor over a white tile (copy from the [COLOUR] log)
#define WHITE_REF_F2     1000
#define WHITE_REF_F3     1000
#define WHITE_REF_F7     1000
#define WHITE_REF_F8     1000
#define WHITE_REF_CLEAR  1000

// Thresholds on the normalised values (white = brightness 1.0, blueness ~1.0)
#define BLUE_MIN_BLUENESS     1.5    // blueness at or above this (and bright enough) = blue
#define BLUE_MIN_BRIGHTNESS   0.15   // stops a near-black reading with a noisy ratio being called blue
#define BLACK_MAX_BRIGHTNESS  0.2    // brightness at or below this = black. Keep well under 0.5
#define COLOUR_RATIO_EPS      0.02   // avoids dividing by ~0 on black

// ---------- Blue / black tile handling ----------
#define COLOUR_SENSOR_OFFSET 60     // mm the colour sensor sits AHEAD of the robot's turning centre (negative if behind). MEASURE THIS
#define BLUE_WAIT_MS         5000   // add a little margin if the rules say "at least 5 seconds"
#define BLUE_FLASH_MS        250
#define REVERSE_SPEED        60
#define REVERSE_TIMEOUT_MS   3000
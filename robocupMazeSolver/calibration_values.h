//Theoritically should be in mm, update during calibration day of robocup
#define wallThreshold 160
#define frontWallThreshold 100
#define tileSize 300
#define WallOffset 75

//Various stuff to align, also theoritically in mm
#define SETTLE_MS              100   // pause after stopping so momentum dies before a turn
#define FRONT_CENTER_DIST      75    // closest front ToF reading (mm) when the bot is centred in a tile
#define FRONT_ALIGN_TOL        10     // mm either side of FRONT_CENTER_DIST counts as "there"
#define FRONT_ALIGN_KP         1.5
#define FRONT_ALIGN_MAX_SPEED  50
#define FRONT_ALIGN_MIN_SPEED  30    // min speed below which aligning prob wont work
#define FRONT_ALIGN_TIMEOUT_MS 1500


//Response is just a little bit too slow could be better (movement speed also maybe increase during robocup)
#define baseMoveSpeed 80
#define kp_move 0.8
#define ki_move 0.1
#define kd_move 0.1
#define I_MAX_MOVE 200.0


//Mostly perfect dont touch
#define kp_turn 5.5
#define ki_turn 3
#define kd_turn 0.45


#define SERVO_1_GPIO 12
#define SERVO_2_GPIO 13

#define BMP_POLL_RATE 5
#define ALT_BUFFER_SIZE 10
#define VERT_SPEED_BUFFER_SIZE 10

// Buffer for recording the altitude and speed values during the flight
#define FLIGHT_RECORD_BUFFER_SIZE 8000
#define FLIGHT_RECORD_INTERVAL 4

#define DEFAULT_LAUNCH_DETECT_VERT_SPEED 1.5 // m/s
#define LAUNCH_DETECT_COUNT 5

// Number of subsequent vertical speeds that have to read descend
// for apogee detection
#define APOGEE_DETECT_COUNT 5

#define LANDING_DETECT_COUNT 100
#define LANDING_DETECT_SPEED 1

#define SERVO_DEPLOY_DETECT_COUNT 5

// if true the flight computer only arms if at least one servo
// has valid deployment settings configured
//#define REQUIRE_DEPLOYMENT_SETTING_FOR_ARM 
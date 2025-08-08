//ddsm115 ros2
#include <cstdint>
#include <micro_ros_arduino.h>
#include <micro_ros_platformio.h>
#include <M5Unified.h>
#include <Arduino.h>
#include <stdio.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include "keys.h"
#include <geometry_msgs/msg/twist.h>
#include <FastLED.h>
#include <std_msgs/msg/int32.h>
#include "PID.h"

//assign stop pin #1
const uint8_t stop_button_pin1 = 1;

//LED settings
#define PIN_LED    21 //full color led assign G21
#define NUM_LEDS   1  //number of full color led

CRGB leds[NUM_LEDS];

// serial buffer
unsigned char sendbuf[32];
unsigned char recvbuf[32];

//variable
unsigned long pre_time;
String mode;

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}
#define EXECUTE_EVERY_N_MS(MS, X)  do { \
  static volatile int64_t init = -1; \
  if (init == -1) { init = uxr_millis();} \
  if (uxr_millis() - init > MS) { X; init = uxr_millis();} \
} while (0)\


rclc_support_t support;
rcl_node_t node;
rcl_timer_t timer;
rclc_executor_t executor;
rcl_allocator_t allocator;
rcl_subscription_t subscriber;
geometry_msgs__msg__Twist msg;
bool micro_ros_init_successful;

enum states {
  WAITING_AGENT,
  AGENT_AVAILABLE,
  AGENT_CONNECTED,
  AGENT_DISCONNECTED
} state;

const int watch_dog_msec = 1000;
int last_control_msec = 0;

void timer_callback(rcl_timer_t * timer, int64_t last_call_time)
{
  RCLC_UNUSED(last_call_time); 
}

double w_r=0, w_l=0;
double current_w_r = 0, current_w_l = 0;
PID pid_r(0.5, 0.1, 0.1);
PID pid_l(0.5, 0.1, 0.1);
//wheel_rad is the wheel radius ,wheel_sep is
double wheel_rad = 0.100, wheel_sep = 0.235;
int lowSpeed = 200;
int highSpeed = 50;
double speed_ang=0, speed_lin=0;

// twist message cb

void subscription_callback(const void *msgin)
{
  const geometry_msgs__msg__Twist *msg = (const geometry_msgs__msg__Twist *)msgin;  
  const float speed_ang = (msg->angular.z);
  const float speed_lin = (msg->linear.x);

  double target_w_r = ((speed_lin/(wheel_rad)) + ((speed_ang*wheel_sep)/(2.0*wheel_rad)))*-5;
  double target_w_l = ((speed_lin/(wheel_rad)) - ((speed_ang*wheel_sep)/(2.0*wheel_rad)))*5;

  pid_r.set_setpoint(target_w_r);
  pid_l.set_setpoint(target_w_l);

  last_control_msec = millis();
}

// Functions create_entities and destroy_entities can take several seconds.
// In order to reduce this rebuild the library with
// - RMW_UXRCE_ENTITY_CREATION_DESTROY_TIMEOUT=0
// - UCLIENT_MAX_SESSION_CONNECTION_ATTEMPTS=3

bool create_entities()
{
  allocator = rcl_get_default_allocator();

  // create init_options
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));

  // create node
  RCCHECK(rclc_node_init_default(&node, "micro_ros_arduino_node", "", &support));

  // create subscriber
  RCCHECK(rclc_subscription_init_default(
      &subscriber,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
      "cmd_vel")); //"micro_ros_arduino_twist_subscriber"));
  

  // create timer,
  const unsigned int timer_timeout = 1000;
  RCCHECK(rclc_timer_init_default(
    &timer,
    &support,
    RCL_MS_TO_NS(timer_timeout),
    timer_callback));



  // create executor
  executor = rclc_executor_get_zero_initialized_executor();
  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCCHECK(rclc_executor_add_subscription(&executor, &subscriber, &msg, &subscription_callback, ON_NEW_DATA));
  return true;
}

void destroy_entities()
{
  rmw_context_t * rmw_context = rcl_context_get_rmw_context(&support.context);
  (void) rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);

  //rcl_publisher_fini(&publisher, &node);
  rcl_timer_fini(&timer);
  rclc_executor_fini(&executor);
  rcl_node_fini(&node);
  rclc_support_fini(&support);
  RCCHECK(rcl_subscription_fini(&subscriber, &node));
}





// CRC8 lookup table
const uint8_t CRC8Table[256] = {
    0, 94, 188, 226, 97, 63, 221, 131, 194, 156, 126, 32, 163, 253, 31, 65,
    157, 195, 33, 127, 252, 162, 64, 30, 95, 1, 227, 189, 62, 96, 130, 220,
    35, 125, 159, 193, 66, 28, 254, 160, 225, 191, 93, 3, 128, 222, 60, 98,
    190, 224, 2, 92, 223, 129, 99, 61, 124, 34, 192, 158, 29, 67, 161, 255,
    70, 24, 250, 164, 39, 121, 155, 197, 132, 218, 56, 102, 229, 187, 89, 7,
    219, 133, 103, 57, 186, 228, 6, 88, 25, 71, 165, 251, 120, 38, 196, 154,
    101, 59, 217, 135, 4, 90, 184, 230, 167, 249, 27, 69, 198, 152, 122, 36,
    248, 166, 68, 26, 153, 199, 37, 123, 58, 100, 134, 216, 91, 5, 231, 185,
    140, 210, 48, 110, 237, 179, 81, 15, 78, 16, 242, 172, 47, 113, 147, 205,
    17, 79, 173, 243, 112, 46, 204, 146, 211, 141, 111, 49, 178, 236, 14, 80,
    175, 241, 19, 77, 206, 144, 114, 44, 109, 51, 209, 143, 12, 82, 176, 238,
    50, 108, 142, 208, 83, 13, 239, 177, 240, 174, 76, 18, 145, 207, 45, 115,
    202, 148, 118, 40, 171, 245, 23, 73, 8, 86, 180, 234, 105, 55, 213, 139,
    87, 9, 235, 181, 54, 104, 138, 212, 149, 203, 41, 119, 244, 170, 72, 22,
    233, 183, 85, 11, 136, 214, 52, 106, 43, 117, 151, 201, 74, 20, 246, 168,
    116, 42, 200, 150, 21, 75, 169, 247, 182, 232, 10, 84, 215, 137, 107, 53
};

// CRC8 calculation using lookup table
uint8_t crc8(const uint8_t* data, uint8_t len) {
  uint8_t crc = 0x00;
  while (len--) {
    crc = CRC8Table[crc ^ *data++];
  }
  return crc;
}

void read_motor_velocities() {
    bool motor1_read = false;
    bool motor2_read = false;
    int timeout = 20; // 20ms timeout
    unsigned long start_time = millis();

    while ((!motor1_read || !motor2_read) && (millis() - start_time < timeout)) {
        if (Serial1.available() >= 10) {
            Serial1.readBytes(recvbuf, 10);
            if (crc8(recvbuf, 9) == recvbuf[9]) {
                int16_t velocity = (int16_t)(recvbuf[4] << 8 | recvbuf[5]);
                if (recvbuf[0] == 0x01 && !motor1_read) {
                    current_w_r = velocity;
                    motor1_read = true;
                } else if (recvbuf[0] == 0x02 && !motor2_read) {
                    current_w_l = velocity;
                    motor2_read = true;
                }
            }
        }
    }
}


void setup()
{
  auto cfg = M5.config();
  M5.begin(cfg);
  set_microros_wifi_transports(keys::wifi_ssid, keys::wifi_pass, keys::agent_ip, keys::agent_port);
  delay(2000);
  
  //serial settings
  Serial1.begin(115200, SERIAL_8N1, 44, 43);
  USBSerial.begin(115200); 

  //full color led
  FastLED.addLeds<WS2812B, PIN_LED, GRB>(leds, NUM_LEDS);
  leds[0] = CRGB(40, 40, 40);
  
  // agent
  state = WAITING_AGENT;
  
  //pin mode
  pinMode(stop_button_pin1, INPUT_PULLUP);

  //variable initialize
  mode = "run";

  // set velocity loop mode ID=1
  sendbuf[0] = (unsigned char) 0x01;
  sendbuf[1] = (unsigned char) 0xA0;
  sendbuf[2] = (unsigned char) 0x00;
  sendbuf[3] = (unsigned char) 0x00;
  sendbuf[4] = (unsigned char) 0x00;
  sendbuf[5] = (unsigned char) 0x00;
  sendbuf[6] = (unsigned char) 0x00;
  sendbuf[7] = (unsigned char) 0x00;
  sendbuf[8] = (unsigned char) 0x00;
  sendbuf[9] = (unsigned char) 0x02;
  Serial1.write(sendbuf, 10); 
  delay(5);
  
  // set velocity loop mode ID=2
  sendbuf[0] = (unsigned char) 0x02;
  sendbuf[1] = (unsigned char) 0xA0;
  sendbuf[2] = (unsigned char) 0x00;
  sendbuf[3] = (unsigned char) 0x00;
  sendbuf[4] = (unsigned char) 0x00;
  sendbuf[5] = (unsigned char) 0x00;
  sendbuf[6] = (unsigned char) 0x00;
  sendbuf[7] = (unsigned char) 0x00;
  sendbuf[8] = (unsigned char) 0x00;
  sendbuf[9] = (unsigned char) 0x02;
  Serial1.write(sendbuf, 10); 
  delay(5);
}

void loop()
{
    switch (state) {
    case WAITING_AGENT:
      EXECUTE_EVERY_N_MS(500, state = (RMW_RET_OK == rmw_uros_ping_agent(100, 1)) ? AGENT_AVAILABLE : WAITING_AGENT;);
      break;
    case AGENT_AVAILABLE:
      state = (true == create_entities()) ? AGENT_CONNECTED : WAITING_AGENT;
      if (state == WAITING_AGENT) {
        destroy_entities();
      };
      break;
    case AGENT_CONNECTED:
      EXECUTE_EVERY_N_MS(200, state = (RMW_RET_OK == rmw_uros_ping_agent(100, 1)) ? AGENT_CONNECTED : AGENT_DISCONNECTED;);
      if (state == AGENT_CONNECTED) {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
      }
      break;
    case AGENT_DISCONNECTED:
      destroy_entities();
      state = WAITING_AGENT;
      break;
    default:
      break;
    }

    
  if (digitalRead(stop_button_pin1) == LOW) {
     mode = "stop";
     leds[0] = CRGB::Red;
     FastLED.show();
  } else {
     mode = "run";
     leds[0] = CRGB::Green;
     FastLED.show();    
  }

  if (mode == "run") {
    read_motor_velocities();

    w_r = pid_r.compute(current_w_r);
    w_l = pid_l.compute(current_w_l);

    int16_t wr_cmd = (int16_t)w_r;
    int16_t wl_cmd = (int16_t)w_l;

    // Process packet data ID=1
    sendbuf[0] = (unsigned char)0x01;
    sendbuf[1] = (unsigned char)0x64;
    sendbuf[2] = (unsigned char)(wr_cmd >> 8);
    sendbuf[3] = (unsigned char)(wr_cmd & 0xFF);
    sendbuf[4] = (unsigned char)0x00;
    sendbuf[5] = (unsigned char)0x00;
    sendbuf[6] = (unsigned char)0x02;
    sendbuf[7] = (unsigned char)0x00;
    sendbuf[8] = (unsigned char)0x00;
    sendbuf[9] = crc8(sendbuf, 9);
    Serial1.write(sendbuf, 10);
    delay(2);

    // Process packet data ID=2
    sendbuf[0] = (unsigned char)0x02;
    sendbuf[1] = (unsigned char)0x64;
    sendbuf[2] = (unsigned char)(wl_cmd >> 8);
    sendbuf[3] = (unsigned char)(wl_cmd & 0xFF);
    sendbuf[4] = (unsigned char)0x00;
    sendbuf[5] = (unsigned char)0x00;
    sendbuf[6] = (unsigned char)0x02;
    sendbuf[7] = (unsigned char)0x00;
    sendbuf[8] = (unsigned char)0x00;
    sendbuf[9] = crc8(sendbuf, 9);
    Serial1.write(sendbuf, 10);
    delay(2);

  } else if (mode == "stop") {
    w_r = 0x00;
    w_l = 0x00;
   }
 
  RCCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(1)));
}

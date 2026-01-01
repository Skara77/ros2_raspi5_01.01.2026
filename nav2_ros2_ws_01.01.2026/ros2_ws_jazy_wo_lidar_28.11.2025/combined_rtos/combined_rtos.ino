#include "esp_wifi.h"
#include <WiFi.h>

#include <micro_ros_arduino.h>
#include <stdio.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <sensor_msgs/msg/laser_scan.h>
#include <LDS_YDLIDAR_X4.h>
#include <math.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <rmw_microros/rmw_microros.h>
#include "esp_task_wdt.h"

#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/int32.h>
#include <nav_msgs/msg/odometry.h>
#include <geometry_msgs/msg/vector3.h>

#include <builtin_interfaces/msg/time.h> // Include for time message
#include <rcl/time.h> // Include for time message
#include <Wire.h>
#include <std_msgs/msg/float32.h>
#include <std_msgs/msg/float32_multi_array.h>
//#include <AS5600.h>
#include <PID_v1_bc.h>
#include <sensor_msgs/msg/imu.h> 
#include <string.h> // For memset and strlen
// Added Libraries for IMU
//#include <SparkFun_BNO080_Arduino_Library.h>



#if !defined(ESP32)
#error This example is only available for ESP32 Dev module
#endif

#define NODE_NAME "uros_node"
#define BUF_LEN 1500 // causes a "deserialization error"
#define LED_PIN 2
#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){error_loop();}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

#define ENCODER2_A  13  // Encoder 1 Channel A
#define ENCODER2_B  14  // Encoder 1 Channel B
#define ENCODER1_A  15  // Encoder 2 Channel A
#define ENCODER1_B  4  // Encoder 2 Channel B

#define EXECUTE_EVERY_N_MS(MS, X)  do { \
  static volatile int64_t init = -1; \
  if (init == -1) { init = uxr_millis();} \
  if (uxr_millis() - init > MS) { X; init = uxr_millis();} \
} while (0)\

bool micro_ros_init_successful;
volatile unsigned long lastTime_loop, now_loop;
volatile long left_encoder_loop = 0, left_last_loop = 0;
volatile long right_encoder_loop = 0, right_last_loop = 0;
volatile long right_loop, left_loop;

volatile long  encoder1_count = 0;
volatile long  encoder2_count = 0;

const uint8_t LIDAR_TX_PIN = 17;
const uint8_t LIDAR_RX_PIN = 16;

int8_t L_FORW = 19;
int8_t L_BACK = 18;

int8_t R_FORW = 26;
int8_t R_BACK = 27;

double left_kp = 1.5, left_ki = 30.0, left_kd = 0.0; //kp 2 ki 30

double right_kp = 1.5, right_ki = 30.0, right_kd = 0.0; //kp 2 ki 30 

volatile unsigned long lastTime_left, now_left;
volatile long left_encoder_value = 0, left_last_value = 0;
volatile long left_angle = 0;

volatile long left_stall = 0, right_stall = 0;

volatile unsigned long lastTime_right, now_right;
volatile long right_encoder_value = 0, right_last_value = 0;
volatile long right_angle = 0;

volatile long lastTime_zaman, now_zaman;

const int freq = 1000; //5000
const int pwmChannelL_FORW = 0;
const int pwmChannelL_BACK = 1;
const int pwmChannelR_FORW = 2;
const int pwmChannelR_BACK = 3;
const int resolution = 8;


rcl_subscription_t speed_sub;

rcl_publisher_t left_encoder_pub; 
rcl_publisher_t right_encoder_pub; 

rcl_publisher_t left_input_pub; 
rcl_publisher_t right_input_pub;


rcl_publisher_t publisher;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

std_msgs__msg__Float32MultiArray speed_msg;

std_msgs__msg__Float32 left_encoder_msg; 
std_msgs__msg__Float32 right_encoder_msg; 

std_msgs__msg__Float32 left_input_msg; 
std_msgs__msg__Float32 right_input_msg;

rcl_timer_t imu_timer;
rcl_timer_t encoder_timer_right; 
rcl_timer_t encoder_timer_left;
rcl_timer_t timer_lidar; 


rclc_executor_t executor_core0; 
rclc_executor_t executor_core1; 


double  left_input=0, left_output=0, left_setpoint=0;
double  right_input=0, right_output=0, right_setpoint=0;
volatile double l_output=0;
volatile double r_output=0;



static float memory1[BUF_LEN]; // First buffer for storing angles and distances
static float memory2[BUF_LEN]; // Second buffer for storing angles and distances
static int current_buffer = 0; // 0 for memory1, 1 for memory2


static float read_angle;
static float min_angle = 0;
static float min_angle_final = 0;
static int i = 0;
static int j = 0;
static float max_angle = 0;
static int scan_count = 0;
static int count = 0;
static int count_say = 0;
static int count_ort = 0;
static int ok = 0;





enum states {
  WAITING_AGENT,
  AGENT_AVAILABLE,
  AGENT_CONNECTED,
  AGENT_DISCONNECTED
} state;

#define LED_PIN 2
#define RCCHECK(fn) \
  { \
    rcl_ret_t temp_rc = fn; \
    if ((temp_rc != RCL_RET_OK)) { error_loop("2"); } \
  }
#define RCSOFTCHECK(fn, message) \
  { \
    rcl_ret_t temp_rc = fn; \
    if ((temp_rc != RCL_RET_OK)) { error_loop(message); } \
  }


void error_loop(const char* mesaj) {

    Serial.println(F(mesaj));
    //ESP.restart();
    //delay(2000);

    while (1) {

        digitalWrite(LED_PIN, !digitalRead(LED_PIN));

        delay(500);

    }

}

PID myPID_left(&left_input, &left_output, &left_setpoint, left_kp, left_ki, left_kd, DIRECT);
PID myPID_right(&right_input, &right_output, &right_setpoint, right_kp, right_ki, right_kd, DIRECT);


// Interrupt Service Routine for Encoder 1
void IRAM_ATTR encoder1ISR() {
  if (digitalRead(ENCODER1_A) == digitalRead(ENCODER1_B)) {
    encoder1_count++;
  } else {
    encoder1_count--;
  }
}

// Interrupt Service Routine for Encoder 2
void IRAM_ATTR encoder2ISR() {
  if (digitalRead(ENCODER2_A) == digitalRead(ENCODER2_B)) {
    encoder2_count++;
  } else {
    encoder2_count--;
  }
}



//void speed_callback(std_msgs__msg__Float32MultiArray * msg) {
void speed_callback(const void *msgin) {
  const std_msgs__msg__Float32MultiArray *msg = (const std_msgs__msg__Float32MultiArray *)msgin;

  if (msg->data.size >= 2) {
    left_setpoint = msg->data.data[1];
    right_setpoint = msg->data.data[0];
    //Serial.println("left: ");
    //Serial.println(left_setpoint);
    //Serial.println("right: ");
    //Serial.println(right_setpoint);
  }
  
}


void compute_task_left() {
 //Serial.println("compute");
 //Serial.println(xPortGetCoreID());
 /*
if (left_setpoint >= -55 && left_setpoint <= 55) 
{
 //  myPID_left.SetTunings(1.0, 1.0, 0);
  // if (left_setpoint >= 1 && left_setpoint <= 30 ) {left_setpoint = left_setpoint +20;}
  // if (left_setpoint >= -30 && left_setpoint <= -1) {left_setpoint = left_setpoint - 20;}

  if (left_setpoint >= 1 && left_setpoint <= 30 && right_setpoint >= -30 && right_setpoint <= 30) {left_setpoint = left_setpoint +15;}
  if (left_setpoint >= -30 && left_setpoint <= -1 && right_setpoint >= -30 && right_setpoint <= 30) {left_setpoint = left_setpoint - 15;}
}
//else { myPID_left.SetTunings(1.3, 1.0, 0);}
*/
  myPID_left.Compute();
  if (left_setpoint == 0) {left_output=0;}
  //if (left_output >= 1) {left_output = left_output + 0;}
  //if (left_output <= -1) {left_output = left_output - 0;}
  l_output= left_output;
  pwmOut_left(left_output);
}

void compute_task_right() {

/*
if (right_setpoint >= -55 && right_setpoint <= 55) 
{
  //myPID_right.SetTunings(1.0, 1.0, 0);
   //if (right_setpoint >= 1 && right_setpoint <= 30 ) {right_setpoint = right_setpoint + 20;}
   //if (right_setpoint >= -30 && right_setpoint <= -1 ) {right_setpoint = right_setpoint - 20;}

  if (right_setpoint >= 1 && right_setpoint <= 30 && left_setpoint >= -30 && left_setpoint <= 30) {right_setpoint = right_setpoint + 15;}
  if (right_setpoint >= -30 && right_setpoint <= -1 && left_setpoint >= -30 && left_setpoint <= 30) {right_setpoint = right_setpoint - 15;}
}
//else {myPID_right.SetTunings(1.3, 1.0, 0);}
*/
  myPID_right.Compute();
  if (right_setpoint == 0) {right_output=0;}
//  if (right_output >= 1) {right_output = right_output + 0;}
//  if (right_output <= -1) {right_output = right_output - 0;}
  r_output= right_output;
  pwmOut_right(right_output);
//  vTaskDelay(50 / portTICK_PERIOD_MS);
}


void encoder_publish_callback_right(rcl_timer_t *timer, int64_t last_call_time_right) {

  //Serial.println(xPortGetFreeHeapSize());
  now_right = millis();
  int timeChange_right = (now_right - lastTime_right);
  
  uint32_t right_encoder_value = encoder1_count; //as5600_0.rawAngle();
 
  //right_encoder_value = 4096 - right_encoder_value; //08.02.2025 servo motor version 
  right_angle = right_encoder_value - right_last_value;
  
  /*      
  if (right_angle < -2048) {
    right_angle += 4096;
  } else if (right_angle > 2048) {
    right_angle -= 4096;
  }
*/
   //right_input = (360.0 * 1000 * right_angle) / (3696 * timeChange_right);
   float right_input_send = (360.0 * 1000 * right_angle) / (3696 * timeChange_right);
      
   float right_pub = (360.0 * right_angle) / 3696;
   
   lastTime_right = now_right;
   
   right_last_value = right_encoder_value;

   /*
  if (right_pub > -20.0 && right_pub < 20.0) {
    right_encoder_msg.data = (float)right_pub;
  } else {
    right_encoder_msg.data = 0.0;
  }
  */
  
   right_encoder_msg.data = (float)right_pub;
   
   
   right_input_msg.data = (float)right_input_send; //23.02.2025

   //RCSOFTCHECK(rcl_publish(&right_encoder_pub, &right_encoder_msg, NULL),"hata right");
   
   rcl_publish(&right_input_pub, &right_input_msg, NULL); //23.02.2025

   rcl_ret_t rc = rcl_publish(&right_encoder_pub, &right_encoder_msg, NULL);
      
   if (rc != RCL_RET_OK) {
      rcl_reset_error();
      //rcl_publish(&right_encoder_pub, &right_input_msg, NULL);
      Serial.println("right");
      rcl_ret_t rc = rcl_publish(&right_encoder_pub, &right_encoder_msg, NULL);
      if (rc != RCL_RET_OK) {
      //ESP.restart();
      left_setpoint = 0;
      right_setpoint = 0;
      }
      }
   
}

void encoder_publish_callback_left(rcl_timer_t *timer, int64_t last_call_time_left) {

  now_left = millis();
  int timeChange_left = (now_left - lastTime_left);
  
  uint32_t left_encoder_value = encoder2_count; //as5600_1.rawAngle();
  //left_encoder_value = 4096 - left_encoder_value;
  left_angle = left_encoder_value - left_last_value;
  
  /*      
  if (left_angle < -2048) {
    left_angle += 4096;
  } else if (left_angle > 2048) {
    left_angle -= 4096;
  }
*/
  // left_input = (360.0 * 1000 * left_angle) / (3696 * timeChange_left);  //168 x 22
   float left_input_send = (360.0 * 1000 * left_angle) / (3696 * timeChange_left);  //168 x 22
   float left_pub = (360.0 * left_angle) / 3696;

   lastTime_left = now_left;
   left_last_value = left_encoder_value;

/*
  if (left_pub > -20.0 && left_pub < 20.0) {
    left_encoder_msg.data = (float)left_pub;
  } else {
    left_encoder_msg.data = 0.0;
  }
*/

  left_encoder_msg.data = (float)left_pub;

  left_input_msg.data = (float)left_input_send; //input; // 23.02.2025

 // RCSOFTCHECK(rcl_publish(&left_encoder_pub, &left_encoder_msg, NULL), "hata left");
 
  rcl_publish(&left_input_pub, &left_input_msg, NULL);  //23.02.2025
   rcl_ret_t rc = rcl_publish(&left_encoder_pub, &left_encoder_msg, NULL);
        
   if (rc != RCL_RET_OK) {
      rcl_reset_error();
      //rcl_publish(&left_encoder_pub, &left_encoder_msg, NULL);
       Serial.println("left");
      rcl_ret_t rc = rcl_publish(&left_encoder_pub, &left_encoder_msg, NULL);
      if (rc != RCL_RET_OK) {
      left_setpoint = 0;
      right_setpoint = 0;
        //ESP.restart();
      }
      }
    
}



void pwmOut_left(int left_out) {
  if (left_out > 0) {
     ledcWrite(pwmChannelL_FORW, left_out);
     ledcWrite(pwmChannelL_BACK, 0);
     }else {
     ledcWrite(pwmChannelL_FORW, 0);
     ledcWrite(pwmChannelL_BACK, abs(left_out));
  } 
  }

void pwmOut_right(int right_out) {
  if (right_out > 0) {
     ledcWrite(pwmChannelR_FORW, right_out);
     ledcWrite(pwmChannelR_BACK, 0);
   } else {
     ledcWrite(pwmChannelR_FORW, 0);
     ledcWrite(pwmChannelR_BACK, abs(right_out));
    }
   }

void destroy_entities()
{
  rmw_context_t * rmw_context = rcl_context_get_rmw_context(&support.context);
  (void) rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);
  rcl_publisher_fini(&left_encoder_pub, &node);
  rcl_publisher_fini(&right_encoder_pub, &node);
  rcl_publisher_fini(&left_input_pub, &node);
  rcl_publisher_fini(&right_input_pub, &node);

  rcl_subscription_fini(&speed_sub, &node);

  rcl_timer_fini(&encoder_timer_left);
  rcl_timer_fini(&encoder_timer_right);


  rclc_executor_fini(&executor_core0);
  rclc_executor_fini(&executor_core1);
  rcl_node_fini(&node);
  rclc_support_fini(&support);
}

bool create_entities()
{
allocator = rcl_get_default_allocator(); //

    RCCHECK(rclc_support_init(&support, 0, NULL, &allocator)); //
    RCCHECK(rclc_node_init_default(&node, NODE_NAME, "", &support)); //

    // Initialize publishers for encoder data
    RCCHECK(rclc_publisher_init_default(&left_encoder_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), "left_encoder"));
    RCCHECK(rclc_publisher_init_default(&right_encoder_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), "right_encoder"));

    // Initialize publishers for input data
    RCCHECK(rclc_publisher_init_default(&left_input_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), "left_input")); ////////////
    RCCHECK(rclc_publisher_init_default(&right_input_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), "right_input")); //////////


    RCCHECK(rclc_subscription_init_default(&speed_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "speed"));

  // Timer for publishing encoder data at 20 Hz
    RCCHECK(rclc_timer_init_default(&encoder_timer_left, &support, RCL_MS_TO_NS(100), encoder_publish_callback_left)); //////////////////////////////
    RCCHECK(rclc_timer_init_default(&encoder_timer_right, &support, RCL_MS_TO_NS(100), encoder_publish_callback_right)); //////////////////////////////
  
// Executor to handle callbacks
    RCCHECK(rclc_executor_init(&executor_core0, &support.context, 1, &allocator));
    RCCHECK(rclc_executor_init(&executor_core1, &support.context, 4, &allocator));

    RCCHECK(rclc_executor_add_subscription(&executor_core0, &speed_sub, &speed_msg, &speed_callback, ON_NEW_DATA)); 

    RCCHECK(rclc_executor_add_timer(&executor_core1, &encoder_timer_left)); ////////////////////////////////////////////////////////////////////////
    RCCHECK(rclc_executor_add_timer(&executor_core1, &encoder_timer_right)); ////////////////////////////////////////////////////////////////////////

   return true;

}

void setup() {
  speed_msg.data.capacity = 2; 
  speed_msg.data.size = 2;
  speed_msg.data.data = (float*) malloc(speed_msg.data.capacity * sizeof(float));

  pinMode(ENCODER1_A, INPUT_PULLUP);
  pinMode(ENCODER1_B, INPUT_PULLUP);
  pinMode(ENCODER2_A, INPUT_PULLUP);
  pinMode(ENCODER2_B, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(ENCODER1_A), encoder1ISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENCODER2_A), encoder2ISR, CHANGE);

  // Initialize motors
  pinMode(L_FORW, OUTPUT);
  pinMode(L_BACK, OUTPUT);
  //pinMode(L_enablePin, OUTPUT);
  pinMode(R_FORW, OUTPUT);
  pinMode(R_BACK, OUTPUT);
  //pinMode(R_enablePin, OUTPUT);

  myPID_left.SetMode(AUTOMATIC);
  myPID_left.SetSampleTime(1);
  myPID_left.SetOutputLimits(-255, 255);

  myPID_right.SetMode(AUTOMATIC);
  myPID_right.SetSampleTime(1);
  myPID_right.SetOutputLimits(-255, 255);

  //ledcWriteTone(pwmChannelL_FORW, freq); 
  //ledcAttach(L_FORW, freq, resolution); 
  
  ledcSetup(pwmChannelL_FORW, freq, resolution);
  ledcAttachPin(L_FORW, pwmChannelL_FORW);

  //ledcWriteTone(pwmChannelL_BACK, freq); 
  //ledcAttach(L_BACK, freq, resolution);

  ledcSetup(pwmChannelL_BACK, freq, resolution);
  ledcAttachPin(L_BACK, pwmChannelL_BACK);

  //ledcWriteTone(pwmChannelR_FORW, freq); 
  //ledcAttach(R_FORW, freq, resolution); 

  ledcSetup(pwmChannelR_FORW, freq, resolution);
  ledcAttachPin(R_FORW, pwmChannelR_FORW);

  //ledcWriteTone(pwmChannelR_BACK, freq); 
  //ledcAttach(R_BACK, freq, resolution);

  ledcSetup(pwmChannelR_BACK, freq, resolution);
  ledcAttachPin(R_BACK, pwmChannelR_BACK);


  set_microros_transports();
  //Serial.begin(115200);

 // set_microros_wifi_transports((char*)"Tuna", (char*)"25032009.", (char*)"192.168.1.65", 8888);
  
 // int8_t max_tx_power = 80; // 20 dBm
 // esp_wifi_set_max_tx_power(max_tx_power);

  state = WAITING_AGENT;

    // Initialize the IMU message
  //  memset(&imu_msg, 0, sizeof(sensor_msgs__msg__Imu));
  //  sensor_msgs__msg__Imu__init(&imu_msg);
   
    //esp_task_wdt_init(60000000, true); // 10-second timeout
    //RCSOFTCHECK(rmw_uros_sync_session(1000), "hata rmw_uros");
   
}

void loop() {

  bool agent_up = rmw_uros_ping_agent(100, 10);
  switch (state) {
    case WAITING_AGENT:
      EXECUTE_EVERY_N_MS(500, state = (RMW_RET_OK == rmw_uros_ping_agent(100, 5)) ? AGENT_AVAILABLE : WAITING_AGENT;);
      break;
    case AGENT_AVAILABLE:
      state = (true == create_entities()) ? AGENT_CONNECTED : WAITING_AGENT;
      if (state == WAITING_AGENT) {
        destroy_entities();
      };
      break;
    case AGENT_CONNECTED:
      EXECUTE_EVERY_N_MS(200, state = (RMW_RET_OK == rmw_uros_ping_agent(100, 5)) ? AGENT_CONNECTED : AGENT_DISCONNECTED;);
      if (state == AGENT_CONNECTED) {
        rclc_executor_spin_some(&executor_core0, RCL_MS_TO_NS(0));
        rclc_executor_spin_some(&executor_core1, RCL_MS_TO_NS(0));
      }
      break;
    case AGENT_DISCONNECTED:
      destroy_entities();
      state = WAITING_AGENT;
      break;
    default:
      break;
  }
/*
  now_zaman = millis();
  int timeChange_zaman = (now_zaman - lastTime_zaman);
    if (timeChange_zaman > 10000) {
    RCSOFTCHECK(rmw_uros_sync_session(1000), "hata rmw_uros");
    lastTime_zaman = now_zaman;
  }
  */
/*
  volatile unsigned long lastTime_loop, now_loop;
  volatile long left_encoder_loop = 0, left_last_loop = 0;
  volatile long right_encoder_loop = 0, right_last_loop = 0;
  volatile long right_loop, left_loop;
*/
   now_loop = millis();
   int timeChange_loop = (now_loop - lastTime_loop);
   if(timeChange_loop>=10 )
   {
      right_encoder_loop = encoder1_count;
      right_loop = right_encoder_loop - right_last_loop;
      left_encoder_loop = encoder2_count;
      left_loop = left_encoder_loop - left_last_loop;
      right_input = (360.0 * 1000 * right_loop) / (3696 * timeChange_loop);
      left_input = (360.0 * 1000 * left_loop) / (3696 * timeChange_loop);  //168 x 22
      lastTime_loop=now_loop;
      left_last_loop=left_encoder_loop;
      right_last_loop=right_encoder_loop;
   }

  //compute_task();
  compute_task_left();
  compute_task_right();
 // rclc_executor_spin_some(&executor_core0, RCL_MS_TO_NS(0));
 // rclc_executor_spin_some(&executor_core1, RCL_MS_TO_NS(0));
 }


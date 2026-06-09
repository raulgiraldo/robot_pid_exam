#include <micro_ros_arduino.h>

#include <stdio.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <geometry_msgs/msg/twist.h>

#include <std_msgs/msg/string.h>

#include <nav_msgs/msg/odometry.h>

// ====================
// MOTOR 1
// ====================
#define PWM1 32
#define IN1 22
#define IN2 23

// ====================
// MOTOR 2
// ====================
#define PWM2 26
#define IN3 33
#define IN4 25

// ====================
// Encoders
// ====================

#define ENC1_A 21
#define ENC1_B 19

#define ENC2_A 17
#define ENC2_B 18

volatile long ticks1 = 0;
volatile long ticks2 = 0;

unsigned long lastPrint = 0;

long lastTicks1 = 0;
long lastTicks2 = 0;

float rpm1 = 0;
float rpm2 = 0;

unsigned long lastRPMTime = 0;

const float TICKS_PER_REV = 140.0;


const int freq = 5000;
const int resolution = 8;

const int channel1 = 0;
const int channel2 = 1;

rcl_subscription_t subscriber;
geometry_msgs__msg__Twist msg;
rclc_executor_t executor;
rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
float linear_x = 0.0;
float angular_z = 0.0;

float targetRPM1 = 0;
float targetRPM2 = 0;

float Kp = 0.08;
float Ki = 0.02;
float Kd = 0.001;

float error1 = 0;
float error2 = 0;

float integral1 = 0;
float integral2 = 0;

float previousError1 = 0;
float previousError2 = 0;

float pwmPID1 = 80;
float pwmPID2 = 80;



rcl_publisher_t status_pub;
std_msgs__msg__String status_msg;

char status_buffer[150];

float x_robot = 0.0;
float y_robot = 0.0;
float theta_robot = 0.0;

unsigned long lastOdomTime = 0;


rcl_publisher_t odom_publisher;

nav_msgs__msg__Odometry odom_msg;


#define LED_PIN 2

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){error_loop();}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){error_loop();}}

void error_loop(){
  while(1){
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    delay(100);
  }
}



void subscription_callback(const void *msgin)
{
  const geometry_msgs__msg__Twist * msg =
      (const geometry_msgs__msg__Twist *)msgin;

  linear_x  = msg->linear.x;
  angular_z = msg->angular.z;


    const float L = 0.176;   // distancia entre ruedas

    targetRPM1 =
        (linear_x - angular_z * L / 2.0) * 1100.0;

    targetRPM2 =
        (linear_x + angular_z * L / 2.0) * 1100.0;
  digitalWrite(LED_PIN, !digitalRead(LED_PIN));
}


void IRAM_ATTR encoder1ISR()
{
  if (digitalRead(ENC1_B))
    ticks1++;
  else
    ticks1--;
}

void IRAM_ATTR encoder2ISR()
{
  if (digitalRead(ENC2_B))
    ticks2++;
  else
    ticks2--;
}

void actualizarPID()
{
    float dt = 0.1;

    error1 = targetRPM1 - abs(rpm1);
    error2 = targetRPM2 - abs(rpm2);

    integral1 += error1 * dt;
    integral2 += error2 * dt;

    float derivative1 =
        (error1 - previousError1) / dt;

    float derivative2 =
        (error2 - previousError2) / dt;

    pwmPID1 +=
        Kp * error1 +
        Ki * integral1 +
        Kd * derivative1;

    pwmPID2 +=
        Kp * error2 +
        Ki * integral2 +
        Kd * derivative2;

    pwmPID1 = constrain(pwmPID1, 0, 255);
    pwmPID2 = constrain(pwmPID2, 0, 255);

    previousError1 = error1;
    previousError2 = error2;
}





void setup() {
  set_microros_transports();
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);  
  
  delay(2000);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  ledcSetup(channel1, freq, resolution);
  ledcAttachPin(PWM1, channel1);

  ledcSetup(channel2, freq, resolution);
  ledcAttachPin(PWM2, channel2);

  pinMode(ENC1_A, INPUT_PULLUP);
  pinMode(ENC1_B, INPUT_PULLUP);

  pinMode(ENC2_A, INPUT_PULLUP);
  pinMode(ENC2_B, INPUT_PULLUP);

  attachInterrupt(
      digitalPinToInterrupt(ENC1_A),
      encoder1ISR,
      RISING);

  attachInterrupt(
      digitalPinToInterrupt(ENC2_A),
      encoder2ISR,
      RISING);
  

  allocator = rcl_get_default_allocator();

   //create init_options
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));

  // create node
  RCCHECK(rclc_node_init_default(&node, "micro_ros_arduino_node", "", &support));

  RCCHECK(rclc_publisher_init_default(
      &status_pub,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
      "/robot_status"));


  // create subscriber
  RCCHECK(rclc_subscription_init_default(
  &subscriber,
  &node,
  ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
  "/cmd_vel"));

  RCCHECK(rclc_publisher_init_default(
      &odom_publisher,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
      "/odom"));


  // create executor
  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCCHECK(rclc_executor_add_subscription(&executor, &subscriber, &msg, &subscription_callback, ON_NEW_DATA));

  status_msg.data.data = status_buffer;
  status_msg.data.capacity = sizeof(status_buffer);

}

void moverRobot()
{
    int pwm_left  = (int)pwmPID1;
    int pwm_right = (int)pwmPID2;

    bool adelante = (linear_x >= 0);

    if(adelante)
    {
        digitalWrite(IN1, HIGH);
        digitalWrite(IN2, LOW);

        digitalWrite(IN3, HIGH);
        digitalWrite(IN4, LOW);
    }
    else
    {
        digitalWrite(IN1, LOW);
        digitalWrite(IN2, HIGH);

        digitalWrite(IN3, LOW);
        digitalWrite(IN4, HIGH);
    }

    ledcWrite(channel1, pwm_left);
    ledcWrite(channel2, pwm_right);
}


void actualizarOdometrias()
{
    float r = 0.0225;      // radio rueda
    float L = 0.176;       // distancia entre ruedas

    float dt = 0.1;

    float w_left =
        rpm1 * 2.0 * PI / 60.0;

    float w_right =
        rpm2 * 2.0 * PI / 60.0;

    float v_left =
        w_left * r;

    float v_right =
        w_right * r;

    float v =
        (v_right + v_left) / 2.0;

    float w =
        (v_right - v_left) / L;

    x_robot +=
        v * cos(theta_robot) * dt;

    y_robot +=
        v * sin(theta_robot) * dt;

    theta_robot +=
        w * dt;

    odom_msg.pose.pose.position.x =
        x_robot;

    odom_msg.pose.pose.position.y =
        y_robot;

    odom_msg.header.frame_id.data = (char*)"odom";
    odom_msg.child_frame_id.data = (char*)"base_link";

    odom_msg.pose.pose.position.z =
        0.0;

    odom_msg.twist.twist.linear.x =
        v;

    odom_msg.twist.twist.angular.z =
        w;

    odom_msg.pose.pose.orientation.x = 0.0;
    odom_msg.pose.pose.orientation.y = 0.0;

    odom_msg.pose.pose.orientation.z =
        sin(theta_robot / 2.0);

    odom_msg.pose.pose.orientation.w =
        cos(theta_robot / 2.0);

    RCSOFTCHECK(
        rcl_publish(
            &odom_publisher,
            &odom_msg,
            NULL));
}


void loop() {
  RCCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100)));
  moverRobot();

  if(millis() - lastPrint > 1000)
  {
      lastPrint = millis();

      Serial.print("Ticks M1: ");
      Serial.println(ticks1);

      Serial.print(" | Ticks M2: ");
      Serial.println(ticks2);
  }
  if (millis() - lastRPMTime >= 100)
  {
      long currentTicks1 = ticks1;
      long currentTicks2 = ticks2;

      long delta1 = currentTicks1 - lastTicks1;
      long delta2 = currentTicks2 - lastTicks2;

      rpm1 = -(delta1 * 600.0) / TICKS_PER_REV;
      rpm2 = (delta2 * 600.0) / TICKS_PER_REV;

      actualizarOdometrias();

      lastTicks1 = currentTicks1;
      lastTicks2 = currentTicks2;

      lastRPMTime = millis();

      actualizarPID();

      snprintf(
          status_buffer,
          sizeof(status_buffer),
          "OBJ=%.1f RPM1=%.1f RPM2=%.1f PWM1=%.1f PWM2=%.1f",
          targetRPM1,
          rpm1,
          rpm2,
          pwmPID1,
          pwmPID2);

      status_msg.data.size = strlen(status_buffer);

      RCSOFTCHECK(
          rcl_publish(
              &status_pub,
              &status_msg,
              NULL));

      Serial.print("RPM1:");
      Serial.print(rpm1);

      Serial.print(" RPM2:");
      Serial.print(rpm2);

      Serial.print(" PWM1:");
      Serial.print(pwmPID1);

      Serial.print(" PWM2:");
      Serial.println(pwmPID2);
  }

  delay(20);
}

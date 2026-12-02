#include <Arduino.h>
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <rosidl_runtime_c/string_functions.h>
#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <std_msgs/msg/float32_multi_array.h>

//wiring scheme, connects ESP32-S3 (microcontroller) and AT8236 (motordriver)
//the esp32 I am using is from Adafruit, the AT8236 board is from Yahboom
//edit these pin numbers as needed to accomodate your setup
const int L_IN1 = 6, L_IN2 = 7;   // left motor/wheel -> AT8236 
const int R_IN1 = 5, R_IN2 = 4;   // right motor/wheel -> AT8236 (swapped because originally motor A spun wheel backwards)

//encoder wiring: each motor's hall encoder has two signals (A and B) -> ESP32 GPIO
//checked with multimeter first: encoder signals peak at ~3.3V, safe for ESP32 pins
const int R_ENC_A = 10, R_ENC_B = 11;   // E1A, E1B (motor A, right wheel)
const int L_ENC_A = 12, L_ENC_B = 13;   // E2A, E2B (motor B, left wheel)

//robot measurements, all in meters (ROS standard units)
const float WHEEL_SEP = 0.12;     // m, measure center-to-center of wheels
const float WHEEL_RADIUS = 0.033;      // m, measured ~66 mm wheel diameter
const float TICKS_PER_REV = 1783.0;    // measured: turned each wheel 10 full turns by hand, ~17830 ticks (4x quadrature decoding)
const float M_PER_TICK = 2.0 * PI * WHEEL_RADIUS / TICKS_PER_REV;   // distance traveled per encoder tick (~0.116 mm)

const float MAX_SPEED = 0.8;      // m/s treated as full PWM (helps map PWM to speed)
const unsigned long TIMEOUT_MS = 500; // stop if no command for this long (0.5 s)
const int MIN_PWM = 120;   // figured this out from troubleshooting: kept raising MIN_PWM until bot was able to turn R/L just slightly
//the threshold MIN_PWM appeared to be ~100, anything below this and the bot couldn't turn, motors board "whined" as it stalled
const unsigned long ODOM_PERIOD_MS = 50;   // publish odometry every 50 ms (20 Hz)

//constants for PI control; K is notation for gain, like a factor that sets strenght of PI response
const float KP = 100.0;    // proportional gain; how much PWM to add per (m/s) of speed error
const float KI = 300.0;      // integral gain; how quickly accumulated error --> extra PWM (to be tuned later)
const float I_MAX = 80.0;  // cap on how much the integral component can adjust PWM 

float iL = 0.0, iR = 0.0;  // each wheel's integral, in PWM units
int pwmL = 0, pwmR = 0;    // last PWM sent, for logging

//declaring nodes and subscriptions to shared topics
rcl_subscription_t sub;
geometry_msgs__msg__Twist cmd_msg;   // incoming /cmd_vel message (renamed from msg to avoid confusion with odom_msg)
rcl_publisher_t odom_pub;            // publisher for /odom
nav_msgs__msg__Odometry odom_msg;    // outgoing odometry message
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
volatile unsigned long lastCmd = 0; //voltatile because it is shared by two tasks, loop() and watchdog
unsigned long lastOdom = 0;

//adding another publisher to gigi_base to publish actual wheel velocities
rcl_publisher_t wheel_speed_pub;
std_msgs__msg__Float32MultiArray wheel_speed_msg;
float wheel_speed_data[6];                      // [L_cmd, R_cmd, L_meas, R_meas]

float vL_cmd = 0.0, vR_cmd = 0.0;      // what each wheel was told (m/s)
float vL_meas = 0.0, vR_meas = 0.0;    // what each wheel actually did (m/s)
unsigned long lastOdomMicros = 0;      // real elapsed time, using esp32 time since boot

//encoder tick counters, updated by interrupts every time an encoder signal changes
//volatile tells the compiler these can change at any moment (from the interrupts)
volatile long rightTicks = 0, leftTicks = 0;
volatile uint8_t rightState = 0, leftState = 0;

//quadrature lookup table: compares old vs new A/B signal pattern to decide
//if the wheel moved one step forward (+1), backward (-1), or not at all (0)
const int8_t QDEC[16] = { 0, +1, -1,  0,
                         -1,  0,  0, +1,
                         +1,  0,  0, -1,
                          0, -1, +1,  0 };

//interrupt functions: run automatically whenever an encoder signal changes
//IRAM_ATTR keeps them in fast memory so they run quickly
void IRAM_ATTR rightISR() {
  uint8_t s = (digitalRead(R_ENC_A) << 1) | digitalRead(R_ENC_B);
  rightTicks += QDEC[(rightState << 2) | s];
  rightState = s;
}
void IRAM_ATTR leftISR() {
  uint8_t s = (digitalRead(L_ENC_A) << 1) | digitalRead(L_ENC_B);
  leftTicks += QDEC[(leftState << 2) | s];
  leftState = s;
}

//robot's estimated position: x, y in meters, theta (heading) in radians
//starts at 0,0,0 = wherever the robot is when it powers on (the "odom" frame origin)
float x = 0.0, y = 0.0, theta = 0.0;
long prevLeft = 0, prevRight = 0;

//this function is used to "guess" the PWM signal needed to get the wheels to turn the desired (commanded) speed
int feedforward(float v) { //the input of this function is v, the commanded speed (m/s)
  if (fabs(v) < 0.001) return 0; //if commanded speed is basically zero, assign PWM 0
  int pwm = MIN_PWM + (int)(fabs(v) / MAX_SPEED * (255 - MIN_PWM)); //maps v as a fraction of max speed, then scales it across valid PWM value range
  //MIN_PWM implemented after testing to make sure motors get enough signal to turn
  return (v > 0) ? pwm : -pwm; //output is a PWM between -255 and +255
}

//this function sets the speed of both motors, implementing that "guess" PWM from feedforward function
void setMotorPWM(int in1, int in2, int pwm) {
  pwm = constrain(pwm, -255, 255);
  if (pwm >= 0) { analogWrite(in1, pwm);  analogWrite(in2, 0); }
  else          { analogWrite(in1, 0);    analogWrite(in2, -pwm); }
}

//declaring and defining the function that will stop motors (useful if cmd_vel stops coming through, prevents robot from continuing on forever)
void stopMotors() { setMotorPWM(L_IN1, L_IN2, 0); setMotorPWM(R_IN1, R_IN2, 0); }

//the PI function
int piControl(float vCmd, float vMeas, float &integ, float dt) {
  if (fabs(vCmd) < 0.001) {   // if practically no command for speed, stop and forget past error
    integ = 0.0;
    return 0;
  }
  float err = vCmd - vMeas; //remembering error in velocity as wheels spin
  integ += KI * err * dt; //accumulate + compute the error
  integ = constrain(integ, -I_MAX, I_MAX); //caps error, correction can never exceed +/- I_MAX
  return feedforward(vCmd) + (int)(KP * err + integ); //adjusts PWM to assign to motors, adjusted based on error
}

//this function will be used to turn commands sent over cmd_vel into velocity form (m/s)
void cmdVelCb(const void *m) {
  const auto *t = (const geometry_msgs__msg__Twist *)m;
  float v = t->linear.x, w = t->angular.z; //v linear velocity w (omega) angular velocity; t is a pointer to these velocities
  vL_cmd = v - w * WHEEL_SEP / 2;
  vR_cmd = v + w * WHEEL_SEP / 2;
  lastCmd = millis();
}

//odometry: turns encoder ticks into the robot's estimated position and publishes it on /odom
//this is the reverse of cmdVelCb: there, robot motion -> wheel speeds; here, wheel motion -> robot motion
void updateOdometry() {
  //copy tick counts with interrupts paused, so they can't change halfway through reading
  noInterrupts();
  long r = rightTicks;
  long l = -leftTicks;   // left encoder counts negative going forward (mounted mirrored), so flip its sign
  interrupts();

  unsigned long nowMicros = micros(); //returns the number of microseconds since the esp32 was booted on
  float dt = (nowMicros - lastOdomMicros) / 1000000.0; //change in time since last odometry reading
  lastOdomMicros = nowMicros;

  //how far each wheel moved since the last update (m)
  float dR = (r - prevRight) * M_PER_TICK; //how far the right wheel moved since last odometry reading
  float dL = (l - prevLeft)  * M_PER_TICK; //how far the left wheel moved since last odometry reading
  vL_meas = dL / dt; //calculating actual velocity of left wheel based on change in distance over dt
  vR_meas = dR / dt; //calculating actual velocity of right wheel based on change in distance over dt
  pwmL = piControl(vL_cmd, vL_meas, iL, dt);
  pwmR = piControl(vR_cmd, vR_meas, iR, dt);
  setMotorPWM(L_IN1, L_IN2, pwmL);
  setMotorPWM(R_IN1, R_IN2, pwmR);
  prevRight = r;
  prevLeft = l;

  //how the robot moved: forward distance = average of wheels; turning = difference between wheels
  float ds = (dR + dL) / 2.0;
  float dth = (dR - dL) / WHEEL_SEP;

  //add this small motion onto the running position estimate (dead reckoning)
  //uses the heading halfway through the step for better accuracy on curves
  x += ds * cos(theta + dth / 2.0);
  y += ds * sin(theta + dth / 2.0);
  theta += dth;

  //timestamp the message using the clock synced with the Pi (see setup)
  int64_t ns = rmw_uros_epoch_nanos();
  odom_msg.header.stamp.sec = (int32_t)(ns / 1000000000LL);
  odom_msg.header.stamp.nanosec = (uint32_t)(ns % 1000000000LL);

  //position and heading (ROS stores heading as a quaternion; for rotation about z only, z = sin(theta/2), w = cos(theta/2))
  odom_msg.pose.pose.position.x = x;
  odom_msg.pose.pose.position.y = y;
  odom_msg.pose.pose.position.z = 0.0;
  odom_msg.pose.pose.orientation.x = 0.0;
  odom_msg.pose.pose.orientation.y = 0.0;
  odom_msg.pose.pose.orientation.z = sin(theta / 2.0);
  odom_msg.pose.pose.orientation.w = cos(theta / 2.0);

  //current speed, in the robot's own frame
  odom_msg.twist.twist.linear.x = ds / dt;
  odom_msg.twist.twist.angular.z = dth / dt;

  rcl_publish(&odom_pub, &odom_msg, NULL);
  
  //storing the velocity (commanded) and velocity (measured) data in an array; gets re-written each time this function loops to stay up-to-date
  wheel_speed_data[0] = vL_cmd;
  wheel_speed_data[1] = vR_cmd;
  wheel_speed_data[2] = vL_meas;
  wheel_speed_data[3] = vR_meas;
  wheel_speed_data[4] = pwmL;
  wheel_speed_data[5] = pwmR;
  rcl_publish(&wheel_speed_pub, &wheel_speed_msg, NULL);
}

//this is like a failsafe, runs every 20 ms and makes sure that, if no new velocity commands were recieved, wheels stop moving
void watchdogTask(void *param) {
  for (;;) {
    if (millis() - lastCmd > TIMEOUT_MS) {
      stopMotors();
      vL_cmd = 0.0;
      vR_cmd = 0.0;
    }
    vTaskDelay(pdMS_TO_TICKS(20));   // check every 20 ms, sleep in between
  }
}

//runs when esp32 is powered on
//gets motors, nodes, subscriptions up and running; connects esp32 to raspberry pi
void setup() {
  pinMode(L_IN1, OUTPUT); pinMode(L_IN2, OUTPUT);
  pinMode(R_IN1, OUTPUT); pinMode(R_IN2, OUTPUT);
  stopMotors();

  //encoder pins as inputs, record their starting state, and attach interrupts
  //so every change on either signal (A or B) gets counted
  pinMode(R_ENC_A, INPUT_PULLUP); pinMode(R_ENC_B, INPUT_PULLUP);
  pinMode(L_ENC_A, INPUT_PULLUP); pinMode(L_ENC_B, INPUT_PULLUP);
  rightState = (digitalRead(R_ENC_A) << 1) | digitalRead(R_ENC_B);
  leftState  = (digitalRead(L_ENC_A) << 1) | digitalRead(L_ENC_B);
  attachInterrupt(digitalPinToInterrupt(R_ENC_A), rightISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_ENC_B), rightISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(L_ENC_A), leftISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(L_ENC_B), leftISR, CHANGE);

  Serial.begin(460800);
  set_microros_serial_transports(Serial);
  delay(2000);

  allocator = rcl_get_default_allocator();
  rclc_support_init(&support, 0, NULL, &allocator);
  rclc_node_init_default(&node, "gigi_base", "", &support);
  rclc_subscription_init_default(&sub, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel");

  //publisher: on gigi_base node, to send out odometry data on /odom
  rclc_publisher_init_default(&odom_pub, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom");

  //another publisher: on to gigi_base node, to send out wheel speed data on /wheel_speeds
  rclc_publisher_init_best_effort(&wheel_speed_pub, &node, //best_effort used to prevent lag in communication between ESP32 and Pi; I was hving some issues with bot stalling 
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray), "wheel_speeds");
  std_msgs__msg__Float32MultiArray__init(&wheel_speed_msg);
  wheel_speed_msg.data.data = wheel_speed_data;
  wheel_speed_msg.data.size = 6;
  wheel_speed_msg.data.capacity = 6;

  //set the odometry message's fixed fields once: which frames it relates (matches the simulation)
  nav_msgs__msg__Odometry__init(&odom_msg);
  rosidl_runtime_c__String__assign(&odom_msg.header.frame_id, "odom");
  rosidl_runtime_c__String__assign(&odom_msg.child_frame_id, "base_footprint");

  //esp32 doesn't know the real time on its own; ask the agent on the pi so timestamps match the pi's clock
  rmw_uros_sync_session(1000);

  rclc_executor_init(&executor, &support.context, 1, &allocator);
  rclc_executor_add_subscription(&executor, &sub, &cmd_msg, &cmdVelCb, ON_NEW_DATA);

  lastOdomMicros = micros(); //updating timestamp of most recent odometry reading

  xTaskCreate(watchdogTask, "watchdog", 2048, NULL, 2, NULL); //running the watchdog task to prevent uncontrolled motion
  //once the watchdog task is started, keeps running independently of loop, so even if loop stalls we can count on it
}

void loop() {
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));

  //compute and publish odometry on a fixed schedule (every ODOM_PERIOD_MS)
  if (millis() - lastOdom >= ODOM_PERIOD_MS) {
    lastOdom = millis();
    updateOdometry();
  }
  //sets velocity command to 0.0 after sufficient time (0.5 s) has passed since last command
  if (millis() - lastCmd > TIMEOUT_MS) {
    stopMotors();
    vL_cmd = 0.0;
    vR_cmd = 0.0;
  }
}
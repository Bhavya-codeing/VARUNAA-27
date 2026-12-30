
#include <Arduino.h>
#include <esp_arduino_version.h>
#include <math.h>

#include <micro_ros_arduino.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <rmw_microros/rmw_microros.h>

#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/int16_multi_array.h>

/* ============== GPIO DEFINITIONS ============== */

// LEFT MOTORS: 1, 2, 3
const uint8_t PWM_PINS[6] = {
  12, 32, 25,
  17, 18, 22
};

const uint8_t DIR_PINS[6] = {
  13, 33, 26,
  5, 19, 23
};

const uint8_t LED_PIN = 2;

/* ============== PWM SETTINGS ============== */

const uint32_t PWM_FREQ = 5000;
const uint8_t PWM_BITS = 8;

const int MAX_PWM = 255;

// Motor direction change delay
const uint32_t DIR_CHANGE_DELAY_US = 2000;

// Stop motors if no command arrives
const uint32_t CMD_TIMEOUT_MS = 500;

/* ============== MICRO-ROS OBJECTS ============== */

rcl_subscription_t subscriber;
rcl_publisher_t pwm_publisher;

rclc_executor_t executor;
rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;

geometry_msgs__msg__Twist cmd_msg = {};

std_msgs__msg__Int16MultiArray pwm_msg = {};

// PWM values: [LEFT, RIGHT]
int16_t pwm_values[2] = {0, 0};

bool pwm_ready[6] = {false};

/* ============== COMMAND VARIABLES ============== */

uint32_t last_cmd_ms = 0;

bool command_active = false;

/* ============== PWM COMPATIBILITY ============== */

// ESP32 Arduino Core 2.x: channel-based PWM
// ESP32 Arduino Core 3.x: pin-based PWM

bool writePWM(uint8_t motor, uint32_t duty)
{
#if ESP_ARDUINO_VERSION_MAJOR >= 3

  return ledcWrite(PWM_PINS[motor], duty);

#else

  ledcWrite(motor, duty);
  return true;

#endif
}

/* ============== MOTOR STOP FUNCTION ============== */

void stopMotors()
{
  for (uint8_t i = 0; i < 6; i++)
  {
    if (pwm_ready[i])
    {
      writePWM(i, 0);
    }
    else
    {
      digitalWrite(PWM_PINS[i], LOW);
    }
  }

  pwm_values[0] = 0;
  pwm_values[1] = 0;

  command_active = false;
}

/* ============== ERROR HANDLING ============== */

void error_loop()
{
  stopMotors();

  while (true)
  {
    digitalWrite(LED_PIN, HIGH);
    delay(100);

    digitalWrite(LED_PIN, LOW);
    delay(100);
  }
}

#define RCCHECK(fn)                    \
do {                                   \
  if ((fn) != RCL_RET_OK) error_loop();\
} while (0)

/* ============== PWM PUBLISHER ============== */

void publishPWM()
{
  rcl_ret_t rc = rcl_publish(
    &pwm_publisher,
    &pwm_msg,
    NULL
  );

  if (rc != RCL_RET_OK)
  {
    rcl_reset_error();
  }
}

/* ============== MOTOR GROUP CONTROL ============== */

// side = 0: LEFT motors
// side = 1: RIGHT motors

void setMotorGroup(uint8_t side, int speed)
{
  const uint8_t start = side * 3;

  const int previous = pwm_values[side];

  // Detect direction reversal
  bool direction_changed =
    (previous != 0 && speed != 0 &&
     ((previous > 0) != (speed > 0)));

  // Stop PWM before changing direction
  if (speed == 0 || direction_changed)
  {
    for (uint8_t i = start; i < start + 3; i++)
    {
      if (!writePWM(i, 0))
      {
        error_loop();
      }
    }
  }

  // Small delay during direction reversal
  if (direction_changed)
  {
    delayMicroseconds(DIR_CHANGE_DELAY_US);
  }

  // Apply new direction and PWM
  if (speed != 0)
  {
    for (uint8_t i = start; i < start + 3; i++)
    {
      digitalWrite(
        DIR_PINS[i],
        speed > 0 ? HIGH : LOW
      );

      if (!writePWM(i, abs(speed)))
      {
        error_loop();
      }
    }
  }

  pwm_values[side] = speed;
}

/* ============== DIFFERENTIAL DRIVE CONTROL ============== */

void controlmotor(double lin, double ang)
{
  // Reject invalid commands
  if (!isfinite(lin) || !isfinite(ang))
  {
    stopMotors();
    publishPWM();
    return;
  }

  // Differential drive mixing
  int lspeed = (int)(
    MAX_PWM * constrain(lin - ang, -1.0, 1.0)
  );

  int rspeed = (int)(
    MAX_PWM * constrain(lin + ang, -1.0, 1.0)
  );

  // Control all three left motors
  setMotorGroup(0, lspeed);

  // Control all three right motors
  setMotorGroup(1, rspeed);

  // Publish left and right PWM
  publishPWM();
}

/* ============== ROS SUBSCRIBER CALLBACK ============== */

void subscription_callback(const void *msgin)
{
  const geometry_msgs__msg__Twist *msg =
    (const geometry_msgs__msg__Twist *)msgin;

  last_cmd_ms = millis();

  command_active = true;

  controlmotor(
    msg->linear.x,
    msg->angular.z
  );
}

/* ============== SETUP ============== */

void setup()
{
  // LED SETUP
  pinMode(LED_PIN, OUTPUT);

  digitalWrite(LED_PIN, HIGH);

  // MOTOR GPIO SETUP
  for (uint8_t i = 0; i < 6; i++)
  {
    pinMode(PWM_PINS[i], OUTPUT);
    digitalWrite(PWM_PINS[i], LOW);

    pinMode(DIR_PINS[i], OUTPUT);
    digitalWrite(DIR_PINS[i], LOW);
  }

  // PWM INITIALIZATION
  for (uint8_t i = 0; i < 6; i++)
  {

#if ESP_ARDUINO_VERSION_MAJOR >= 3

    // ESP32 Core 3.x and newer
    if (!ledcAttach(
          PWM_PINS[i],
          PWM_FREQ,
          PWM_BITS
        ))
    {
      error_loop();
    }

#else

    // ESP32 Core 2.x
    if (ledcSetup(
          i,
          PWM_FREQ,
          PWM_BITS
        ) <= 0)
    {
      error_loop();
    }

    ledcAttachPin(PWM_PINS[i], i);

#endif

    pwm_ready[i] = true;

    if (!writePWM(i, 0))
    {
      error_loop();
    }
  }

  // ENSURE ALL MOTORS ARE STOPPED
  stopMotors();

  // SERIAL AND MICRO-ROS TRANSPORT
  Serial.begin(115200);

  delay(2000);

  set_microros_transports();

  // WAIT FOR MICRO-ROS AGENT
  while (rmw_uros_ping_agent(100, 1) != RMW_RET_OK)
  {
    stopMotors();
    delay(200);
  }

  // ALLOCATOR
  allocator = rcl_get_default_allocator();

  // MICRO-ROS SUPPORT
  RCCHECK(
    rclc_support_init(
      &support,
      0,
      NULL,
      &allocator
    )
  );

  // CREATE NODE
  RCCHECK(
    rclc_node_init_default(
      &node,
      "drive",
      "",
      &support
    )
  );

  // SUBSCRIBER: /cmd_vel1
  RCCHECK(
    rclc_subscription_init_default(
      &subscriber,
      &node,

      ROSIDL_GET_MSG_TYPE_SUPPORT(
        geometry_msgs,
        msg,
        Twist
      ),

      "/cmd_vel1"
    )
  );

  // PUBLISHER: /pwm_array
  RCCHECK(
    rclc_publisher_init_default(
      &pwm_publisher,
      &node,

      ROSIDL_GET_MSG_TYPE_SUPPORT(
        std_msgs,
        msg,
        Int16MultiArray
      ),

      "/pwm_array"
    )
  );

  // INITIALIZE PWM MESSAGE
  pwm_msg.data.data = pwm_values;

  pwm_msg.data.capacity = 2;

  pwm_msg.data.size = 2;

  pwm_values[0] = 0;
  pwm_values[1] = 0;

  // EXECUTOR INITIALIZATION
  RCCHECK(
    rclc_executor_init(
      &executor,
      &support.context,
      1,
      &allocator
    )
  );

  // ADD SUBSCRIPTION
  RCCHECK(
    rclc_executor_add_subscription(
      &executor,
      &subscriber,
      &cmd_msg,
      &subscription_callback,
      ON_NEW_DATA
    )
  );

  // PUBLISH INITIAL ZERO PWM
  publishPWM();

  // NODE READY
  digitalWrite(LED_PIN, LOW);
}

/* ============== COMMAND TIMEOUT ============== */

void checkCommandTimeout()
{
  if (
    command_active &&
    (uint32_t)(millis() - last_cmd_ms) >= CMD_TIMEOUT_MS
  )
  {
    stopMotors();

    publishPWM();
  }
}

/* ============== MAIN LOOP ============== */

void loop()
{
  checkCommandTimeout();

  rcl_ret_t rc = rclc_executor_spin_some(
    &executor,
    RCL_MS_TO_NS(10)
  );

  if (
    rc != RCL_RET_OK &&
    rc != RCL_RET_TIMEOUT
  )
  {
    error_loop();
  }

  checkCommandTimeout();
}

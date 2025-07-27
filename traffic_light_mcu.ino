#include <micro_ros_arduino.h>

#include <example_interfaces/msg/u_int8.h>
#include <example_interfaces/msg/u_int64.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/empty.h>

#include <functional>
#include <stdio.h>

#include "wifi_info.h"

#if !defined(ESP32) && !defined(TARGET_PORTENTA_H7_M7) && !defined(ARDUINO_NANO_RP2040_CONNECT) && !defined(ARDUINO_WIO_TERMINAL)
  #error This example is only avaible for Arduino Portenta, Arduino Nano RP2040 Connect, ESP32 Dev module and Wio Terminal
#endif

#define PUBLISH_HEARTBEAT 0
#define PUBLISH_LIGHTS_STATE 0

#define SERIAL_BAUD_RATE 9600

//#define LOOP_SLEEP_MS 10
#define SPIN_MS 50

#define MICROROS_AGENT_IP "192.168.1.160"
#define MICROROS_AGENT_PORT 8888

#define ENTITY_CREATION_TIMEOUT_MS 20000

#define NODE_NAMESPACE "traffic_light"
#define NODE_NAME "mcu"

#define TOPIC_NAME_HEARTBEAT "~/heartbeat"
#define TOPIC_NAME_LIGHTS_STATE "~/lights_state"
#define TOPIC_NAME_SET_LIGHTS_STATE "~/set_lights_state"
#define TOPIC_NAME_BRING_DOWN "~/bring_down"

#define PIN_CONNECTION_STATUS 3

#define PIN_ERROR 13

#define PIN_RED 10
#define PIN_YLW 11
#define PIN_GRN 12

rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rclc_executor_t executor;

#if PUBLISH_HEARTBEAT
rcl_publisher_t heartbeat_publisher;
example_interfaces__msg__UInt64 heartbeat_msg;
#endif

#if PUBLISH_LIGHTS_STATE
rcl_publisher_t lights_state_publisher;
#endif
example_interfaces__msg__UInt8 lights_state_msg;

//rcl_subscription_t bring_down_sub;
//std_msgs__msg__Empty bring_down_msg;

rcl_subscription_t set_lights_sub;
example_interfaces__msg__UInt8 set_lights_msg;

void soft_error_check(const char* op, const rcl_ret_t rc)
{
  if (rc != RCL_RET_OK)
  {
    Serial.print("Soft error check failed: '");
    Serial.print(op);
    Serial.print("' (error code = ");
    Serial.print(rc);
    Serial.println(")");
  }
}

void strict_error_check(
  const char* op,
  const unsigned int err_flashes,
  const rcl_ret_t rc
)
{
  if (rc != RCL_RET_OK) 
  {
    while(1)
    {
      Serial.print("STRICT error check failed: '");
      Serial.print(op);
      Serial.print("' (error code = ");
      Serial.print(rc);
      Serial.println(")");

      for (unsigned int i = 0; i < err_flashes; i++)
      {
        digitalWrite(PIN_ERROR, HIGH);
        delay(200);
        digitalWrite(PIN_ERROR, LOW);
        delay(50);
      }

      delay(1950);
    }
  }
}

void do_until_success(
  const char* op,
  const std::function<rcl_ret_t()>& func,
  const unsigned int err_flashes,
  const bool print_on_success = true,
  const unsigned int d = 3000
)
{
  rcl_ret_t rc = RCL_RET_OK;
  do {
    rc = func();
    if (rc == RCL_RET_ERROR)
    {
      Serial.print("Failed: '");
      Serial.print(op);
      Serial.print("' (error code = ");
      Serial.print(rc);
      Serial.println("), reattempting...");

      for (unsigned int i = 0; i < err_flashes; i++)
      {
        digitalWrite(PIN_ERROR, HIGH);
        delay(200);
        digitalWrite(PIN_ERROR, LOW);
        delay(100);
      }

      delay(d);
    }
    else if (print_on_success)
    {
      Serial.print("Succeeded: '");
      Serial.print(op);
      Serial.println("'");
    }
  } while (rc == RCL_RET_ERROR);
}

void create_ros_entities()
{
  allocator = rcl_get_default_allocator();

  do_until_success(
    "init support",
    [&] () { return rclc_support_init(&support, 0, NULL, &allocator); },
    1
  );
  delay(1000);

  rmw_uros_set_context_entity_creation_session_timeout(
    rcl_context_get_rmw_context(&support.context),
    ENTITY_CREATION_TIMEOUT_MS
  );

  do_until_success(
    "init node",
    [&] () { return rclc_node_init_default(&node, NODE_NAME, NODE_NAMESPACE, &support); },
    2
  );
  delay(1000);

#if PUBLISH_HEARTBEAT
  strict_error_check(
    "init heartbeat publisher",
    3,
    rclc_publisher_init_best_effort(
      &heartbeat_publisher,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(example_interfaces, msg, UInt64),
      TOPIC_NAME_HEARTBEAT
    )
  );
  delay(1000);
#endif

#if PUBLISH_LIGHTS_STATE
  strict_error_check(
    "init lights state publisher",
    4,
    rclc_publisher_init_best_effort(
      &lights_state_publisher,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(example_interfaces, msg, UInt8),
      TOPIC_NAME_LIGHTS_STATE
    )
  );
  delay(1000);
#endif

  do_until_success(
    "init set lights subscription",
    [&] ()
    {
      return rclc_subscription_init_default(
        &set_lights_sub,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(example_interfaces, msg, UInt8),
        TOPIC_NAME_SET_LIGHTS_STATE
      );
    },
    5
  );
  delay(1000);

  executor = rclc_executor_get_zero_initialized_executor();
  do_until_success(
    "init executor",
    [&] ()
    {
      return rclc_executor_init(
        &executor,
        &support.context,
        1,
        &allocator
      );
    },
    6
  );
  delay(1000);

/*
  do_until_success(
    "add bring down subscription",
    [&] ()
    {
      return rclc_executor_add_subscription(
        &executor,
        &bring_down_sub,
        &bring_down_msg,
        &bring_down_callback,
        ON_NEW_DATA
      );
    },
    7
  );
  delay(1000);
*/

  do_until_success(
    "add set lights subscription",
    [&] ()
    {
      return rclc_executor_add_subscription(
        &executor,
        &set_lights_sub,
        &set_lights_msg,
        &set_lights_callback,
        ON_NEW_DATA
      );
    },
    8
  );

#if PUBLISH_HEARTBEAT
  heartbeat_msg.data = 0;
#endif

  digitalWrite(PIN_CONNECTION_STATUS, HIGH);
  Serial.println("Finished creating entities!");
}

void destroy_ros_entities()
{
  rmw_uros_set_context_entity_destroy_session_timeout(
    rcl_context_get_rmw_context(&support.context),
    0
  );

  //rcl_subscription_fini(&bring_down_sub, &node);
  rcl_subscription_fini(&set_lights_sub, &node);

#if PUBLISH_HEARTBEAT
  rcl_publisher_fini(&heartbeat_publisher, &node);
#endif
#if PUBLISH_LIGHTS_STATE
  rcl_publisher_fini(&lights_state_publisher, &node);
#endif

  rclc_executor_fini(&executor);
  rcl_node_fini(&node);
  rclc_support_fini(&support);

  Serial.println("Finished destroying entities.");
}

void bring_down_callback(const void*)
{
  destroy_ros_entities();
}

bool get_bit(const int value, const int bit_number)
{
  return (value >> bit_number) & 1;
}

void set_lights_callback(const void* msg_in)
{
  lights_state_msg = example_interfaces__msg__UInt8(
    *(static_cast<const example_interfaces__msg__UInt8*>(msg_in))
  );

  const bool red = get_bit(lights_state_msg.data, 0);
  const bool ylw = get_bit(lights_state_msg.data, 1);
  const bool grn = get_bit(lights_state_msg.data, 2);

  digitalWrite(PIN_RED, red ? HIGH : LOW);
  digitalWrite(PIN_YLW, ylw ? HIGH : LOW);
  digitalWrite(PIN_GRN, grn ? HIGH : LOW);

#if PUBLISH_LIGHTS_STATE
  soft_error_check(
    "publish lights state",
    rcl_publish(&lights_state_publisher, &lights_state_msg, NULL)
  );
#endif

  Serial.print("r=");
  Serial.print(static_cast<const char*>(red?"Y":"N"));
  Serial.print(", y=");
  Serial.print(static_cast<const char*>(ylw?"Y":"N"));
  Serial.print(", g=");
  Serial.println(static_cast<const char*>(grn?"Y":"N"));
}

void setup()
{
  Serial.begin(SERIAL_BAUD_RATE);

  set_microros_wifi_transports(
    MICROROS_WIFI_SSID,
    MICROROS_WIFI_PASSWORD,
    MICROROS_AGENT_IP,
    MICROROS_AGENT_PORT
  );

  pinMode(PIN_CONNECTION_STATUS, OUTPUT);
  digitalWrite(PIN_CONNECTION_STATUS, LOW);

  pinMode(PIN_RED, OUTPUT);
  pinMode(PIN_YLW, OUTPUT);
  pinMode(PIN_GRN, OUTPUT);
  digitalWrite(PIN_RED, LOW);
  digitalWrite(PIN_YLW, LOW);
  digitalWrite(PIN_GRN, LOW);

  pinMode(PIN_ERROR, OUTPUT);
  digitalWrite(PIN_ERROR, LOW);

  create_ros_entities();
}

void loop()
{
  do_until_success(
    "executor spin some",
    [&] () { return rclc_executor_spin_some(&executor, RCL_MS_TO_NS(SPIN_MS)); },
    9,
    false
  );

#if PUBLISH_HEARTBEAT
  soft_error_check(
    "publish heartbeat",
    rcl_publish(&heartbeat_publisher, &heartbeat_msg, NULL)
  );
  heartbeat_msg.data++;
#endif
}

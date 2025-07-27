#include <micro_ros_arduino.h>

#define PUBLISH_LIGHTS_STATE 1

#if PUBLISH_LIGHTS_STATE
#include <example_interfaces/msg/u_int8.h>
#endif
#include <traffic_light_mcu_interfaces/msg/consolidated_update.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <array>
#include <functional>
#include <stdio.h>

#include "wifi_info.h"

#define SERIAL_BAUD_RATE 9600

#define SPIN_MS 50

#define MICROROS_AGENT_IP "192.168.1.160"
#define MICROROS_AGENT_PORT 8888

#define ENTITY_CREATION_TIMEOUT_MS 20000

#define NODE_NAMESPACE "traffic_light"
#define NODE_NAME "mcu"

#define TOPIC_NAME_LIGHTS_STATE "~/lights_state"
#define TOPIC_NAME_CONSOLIDATED_UPDATE "~/consolidated_update"

#define PIN_CONNECTION_STATUS 3

#define PIN_ERROR 13

#define PIN_RED 10
#define PIN_YLW 11
#define PIN_GRN 12

rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rclc_executor_t executor;

#if PUBLISH_LIGHTS_STATE
rcl_publisher_t lights_state_publisher;
example_interfaces__msg__UInt8 lights_state_msg;
#endif

rcl_subscription_t consolidated_update_sub;
traffic_light_mcu_interfaces__msg__ConsolidatedUpdate consolidated_update_msg;

traffic_light_mcu_interfaces__msg__TrafficLightStates current_states;
bool last_playback_is_finished;
int last_reached_state;
bool last_playback_is_paused;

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

bool get_bit(const int value, const int bit_number)
{
  return (value >> bit_number) & 1;
}

void set_lights(const bool red, const bool ylw, const bool grn)
{
  digitalWrite(PIN_RED, red ? HIGH : LOW);
  digitalWrite(PIN_YLW, ylw ? HIGH : LOW);
  digitalWrite(PIN_GRN, grn ? HIGH : LOW);

#if PUBLISH_LIGHTS_STATE
  lights_state_msg.data = (red ? 1 : 0) + (ylw ? 2 : 0) + (grn ? 4 : 0);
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

void consolidated_update_callback(const void* msg_in)
{
  consolidated_update_msg = *(static_cast<const traffic_light_mcu_interfaces__msg__ConsolidatedUpdate*>(msg_in));

  if (consolidated_update_msg.state_override_set)
  {
    set_lights(
      get_bit(consolidated_update_msg.state_override, 0),
      get_bit(consolidated_update_msg.state_override, 1),
      get_bit(consolidated_update_msg.state_override, 2)
    );
  }
  else
  {
    if (consolidated_update_msg.new_states_set)
    {
      current_states = consolidated_update_msg.new_states;
      last_reached_state = -1;
      last_playback_is_paused = false;
      last_playback_is_finished = false;
    }

    if (consolidated_update_msg.update_set)
    {
      if (!(last_playback_is_finished || (last_playback_is_paused && consolidated_update_msg.update.is_paused)))
      {
        const auto& update_ts = consolidated_update_msg.update.timestamp;
        int next_reached_state = last_reached_state;
        for (int i = last_reached_state + 1; i < current_states.state_timestamps.size; i++)
        {
          const auto& next_ts = *(current_states.state_timestamps.data + i);
          if ((next_ts.sec > update_ts.sec)
            || ((next_ts.sec == update_ts.sec) && (next_ts.nanosec > update_ts.nanosec)))
          {
              break;
          }
          next_reached_state = i;
        }

        if (next_reached_state != last_reached_state)
        {
          std::array<bool, 3> state_flags;
          for (unsigned int b = 0; b < 3; b++)
          {
            const unsigned int d = (3 * next_reached_state) + b;
            state_flags[b] = get_bit(*(current_states.state_data.data + (d / 8)), d % 8);
          }
          set_lights(state_flags[0], state_flags[1], state_flags[2]);
          last_reached_state = next_reached_state;
        }
      }

      last_playback_is_finished = consolidated_update_msg.update.is_finished;
      last_playback_is_paused = consolidated_update_msg.update.is_paused;
    }
  }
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

#if PUBLISH_LIGHTS_STATE
  strict_error_check(
    "init lights state publisher",
    3,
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
    "init consolidated update subscription",
    [&] ()
    {
      return rclc_subscription_init_default(
        &consolidated_update_sub,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(traffic_light_mcu_interfaces, msg, ConsolidatedUpdate),
        TOPIC_NAME_CONSOLIDATED_UPDATE
      );
    },
    4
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
    5
  );
  delay(1000);

  do_until_success(
    "add consolidated update subscription",
    [&] ()
    {
      return rclc_executor_add_subscription(
        &executor,
        &consolidated_update_sub,
        &consolidated_update_msg,
        &consolidated_update_callback,
        ON_NEW_DATA
      );
    },
    6
  );

  digitalWrite(PIN_CONNECTION_STATUS, HIGH);
  Serial.println("Finished creating entities!");
}

void loop()
{
  do_until_success(
    "executor spin some",
    [&] () { return rclc_executor_spin_some(&executor, RCL_MS_TO_NS(SPIN_MS)); },
    10,
    false
  );
}

#include "traffic_light_playback/mcu.hpp"

#include <rclcpp/logging.hpp>

#include <array>
#include <iostream>
#include <pigpio.h>
#include <unistd.h>

namespace {
    // --- PIN CONFIGURATIONS (BCM Numbering) ---
    const int ZERO_CROSS_PIN = 2; // Shared ZC pin
    const int RED_PIN = 3;
    const int YLW_PIN = 4;
    const int GRN_PIN = 17;
    const std::array<int, 3> DIM_PINS = {RED_PIN, YLW_PIN, GRN_PIN};

    // --- AC POWER FREQUENCY VALUES ---
    // 60Hz half-wave = 8333 microseconds | 50Hz half-wave = 10000 microseconds
    const int AC_HALF_WAVE_US = 8333; 

    // Triac trigger pulse duration (keep it short)
    const int PULSE_WIDTH_US = 20;    

    // Target dimming levels (0 = completely off, 100 = full brightness)
    // Volatile because they are accessed across main and ISR threads
    volatile std::array<int, 3> dim_levels = {0, 0, 0}; 

    // Callback function triggered immediately when a Zero-Cross occurs
    void zero_cross_isr(const int gpio, const int level, const uint32_t tick)
    {
        // level == 0 means falling edge, 1 means rising edge. We check both for ZC.
        for (std::size_t i = 0; i < dim_levels.size(); i++)
        {
            const int level_pct = dim_levels[i];
            
            // Handle boundary conditions cleanly without scheduling delays
            if (level_pct <= 0)
            {
                gpioWrite(DIM_PINS[i], 0); // Keep off
                continue;
            }
            if (level_pct >= 100)
            {
                gpioWrite(DIM_PINS[i], 1); // Keep on
                continue;
            }

            // Calculate how long to wait before turning the TRIAC on.
            // Lower power % means a longer delay (firing angle) into the wave.
            const int delay_us = AC_HALF_WAVE_US - ((AC_HALF_WAVE_US * level_pct) / 100);

            // Hardware-timed microsecond precision trigger pulse via pigpio
            gpioPulse_t pulse[2];
            pulse[0].gpioOn  = 0;
            pulse[0].gpioOff = (1 << DIM_PINS[i]);
            pulse[0].usDelay = delay_us; // Phase cut delay

            pulse[1].gpioOn  = (1 << DIM_PINS[i]);
            pulse[1].gpioOff = 0;
            pulse[1].usDelay = PULSE_WIDTH_US; // Pulse duration to ignite Triac

            gpioWaveClear();
            gpioWaveAddGeneric(2, pulse);
            const int wave_id = gpioWaveCreate();
            if (wave_id >= 0)
            {
                gpioWaveTxSend(wave_id, PI_WAVE_MODE_ONCE);
            }
        }
    }
}

namespace traffic_light_mcu {

Mcu::Mcu() :
    rclcpp::Node("mcu"),
    traffic_light_states_ssv(create_service<traffic_light_mcu_interfaces::srv::PreparePlayback>(
        "prepare_playback",
        std::bind(
            &Mcu::prepare_playback_callback,
            this,
            std::placeholders::_1,
            std::placeholders::_2
        )
    )),
    playback_event_sub(create_subscription<traffic_light_playback_interfaces::msg::PlaybackEvent>(
        "playback_event",
        1,
        std::bind(&Mcu::playback_event_callback, this, std::placeholders::_1)
    )),
    current_plan_set(false),
    current_plan(),
    groud_truth_timestamp_clock(),
    groud_truth_timestamp_playback(),
    last_reached_state_red(-1),
    last_reached_state_ylw(-1),
    last_reached_state_grn(-1),
    playback_paused(false)
{
    RCLCPP_INFO(get_logger(), "Initialized MCU.");
}

Mcu::~Mcu()
{
}

void Mcu::prepare_playback_callback(
    const traffic_light_mcu_interfaces::srv::PreparePlayback::Request::SharedPtr req,
    traffic_light_mcu_interfaces::srv::PreparePlayback::Response::SharedPtr res
)
{
    current_plan = req->plan;
    groud_truth_timestamp_clock = req->start_timestamp;
    groud_truth_timestamp_playback = rclcpp::Duration::from_seconds(0.0);
    current_plan_set = true;
    res->success = true;
}

void Mcu::playback_event_callback(const traffic_light_playback_interfaces::msg::PlaybackEvent& msg)
{
    switch(msg.playback_event)
    {
        case traffic_light_playback_interfaces::msg::PlaybackEvent::PLAYBACK_EVENT_PAUSE:
            playback_paused = true;
            break;

        case traffic_light_playback_interfaces::msg::PlaybackEvent::PLAYBACK_EVENT_RESUME:
            groud_truth_timestamp_clock = rclcpp::Time::now();
            groud_truth_timestamp_playback = msg.current_timestamp;
            playback_paused = false;
            break;

        case traffic_light_playback_interfaces::msg::PlaybackEvent::PLAYBACK_EVENT_FINISH:
            current_plan_set = false;
            break;
    }
}

bool Mcu::is_playback_paused() const
{
    return playback_paused;
}

void Mcu::evaluate(
    const rclcpp::Time& current_time,
    uint16& red_value,
    uint16& ylw_value,
    uint16& grn_value
) const
{
    const auto timestamp = (current_time - groud_truth_timestamp_clock) + groud_truth_timestamp_playback;
}

}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<traffic_light_mcu::Mcu>();

    // Initialize pigpio library
    if (gpioInitialise() < 0)
    {
        std::cerr << "pigpio initialization failed." << std::endl;
        return -1;
    }

    // Configure GPIO modes
    gpioSetMode(ZERO_CROSS_PIN, PI_INPUT);
    gpioSetPullUpDown(ZERO_CROSS_PIN, PI_PUD_UP); // RobotDyn has built-in pullups, but safe to set

    for (std::size_t i = 0; i < dim_levels.size(); i++)
    {
        gpioSetMode(DIM_PINS[i], PI_OUTPUT);
        gpioWrite(DIM_PINS[i], 0); // Start turned off
    }

    // Bind the zero-cross interrupt to both rising and falling edges (EITHER_EDGE)
    // with a 1ms timeout threshold to prevent double-triggering bounce
    gpioSetISRFunc(ZERO_CROSS_PIN, EITHER_EDGE, 0, zero_cross_isr);

    std::cout << "Dimmer system active. Fading channels..." << std::endl;

    try
    {
        while (true)
        {
            // Example Loop: Dynamically fading the 3 channels at different rates
            for (int pct = 0; pct <= 100; pct++)
            {
                dim_levels[0] = pct;        // Fade Up
                dim_levels[1] = 100 - pct;  // Fade Down
                dim_levels[2] = (pct < 50) ? pct * 2 : (100 - pct) * 2; // Split
                usleep(30000); // Step delay
            }
        }
    }
    catch (const std::exception& e)
    {
        std::cout << "Exception encoutered: " << e.what() << std::endl;
    }
    catch (...)
    {
        std::cout << "Unknown exception encountered" << std::endl;
    }

    // Turn off all dimmers on exit
    for (std::size_t i = 0; i < dim_levels.size(); i++)
    {
        gpioWrite(DIM_PINS[i], 0);
    }
    gpioTerminate();
    return 0;
}


/*
 * SPDX-FileCopyrightText: 2022-2023 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "esp_log.h"
#include "driver/mcpwm_prelude.h"
#include "esp_check.h"

static const char *TAG = "servo_control";

// MG996R Servo specifications: 900-2100μs pulse width, center at 1500μs
#define SERVO_MIN_PULSEWIDTH_US 544   // Minimum pulse width in microsecond
#define SERVO_MAX_PULSEWIDTH_US 2400  // Maximum pulse width in microsecond
#define SERVO_PULSE_MIN_DEGREE  0     // Minimum servo angle (actual servo range)
#define SERVO_PULSE_MAX_DEGREE  180   // Maximum servo angle (actual servo range)

// Input angle ranges
#define ROTATION_MIN_DEGREE    0     // Rotation input: 0 to 180
#define ROTATION_MAX_DEGREE    180
#define ELEVATION_MIN_DEGREE   0     // Elevation input: 0 to 90 (maps to 0 to -90)
#define ELEVATION_MAX_DEGREE   90

#define SERVO_ROTATION_GPIO          36        // GPIO for rotation (azimuth) servo
#define SERVO_ELEVATION_GPIO         35        // GPIO for elevation servo
#define SERVO_TIMEBASE_RESOLUTION_HZ 1000000  // 1MHz, 1us per tick
#define SERVO_TIMEBASE_PERIOD        10000    // 10000 ticks, 10ms (100Hz - updated servo update rate)

// Simple sweep motion configuration
// Velocity is in degrees/second; adjust to taste
#define SWEEP_VELOCITY_DEG_PER_SEC   45.0f   // Sweep speed (same for both axes)
#define SERVO_UPDATE_RATE_HZ         500.0f   // Control loop rate (Hz)

static mcpwm_cmpr_handle_t rotation_comparator = NULL;
static mcpwm_cmpr_handle_t elevation_comparator = NULL;

static inline uint32_t angle_to_compare(float angle)
{
    // Map 0-180 degree range to pulse width
    return (uint32_t)((angle - SERVO_PULSE_MIN_DEGREE) * (SERVO_MAX_PULSEWIDTH_US - SERVO_MIN_PULSEWIDTH_US) / 
                      (SERVO_PULSE_MAX_DEGREE - SERVO_PULSE_MIN_DEGREE) + SERVO_MIN_PULSEWIDTH_US);
}

static inline float map_rotation(float input_angle)
{
    // Map 0 to 180 input directly to 0 to 180 servo range (1:1 mapping)
    float clamped = input_angle;
    if (clamped < ROTATION_MIN_DEGREE) clamped = ROTATION_MIN_DEGREE;
    if (clamped > ROTATION_MAX_DEGREE) clamped = ROTATION_MAX_DEGREE;
    
    return clamped;  // Direct 1:1 mapping
}

static inline float map_elevation(float input_angle)
{
    // Map 0 to 90 input range to 90 to 0 servo range (inverted)
    // Input 0 → Servo 90, Input 30 → Servo 60, Input 90 → Servo 0
    float clamped = input_angle;
    if (clamped < ELEVATION_MIN_DEGREE) clamped = ELEVATION_MIN_DEGREE;
    if (clamped > ELEVATION_MAX_DEGREE) clamped = ELEVATION_MAX_DEGREE;
    
    return 90.0f - clamped;  // Invert: 0→90, 90→0
}

void app_main(void)
{
    ESP_LOGI(TAG, "Create timer and operator");
    mcpwm_timer_handle_t timer = NULL;
    mcpwm_timer_config_t timer_config = {
        .group_id = 0,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = SERVO_TIMEBASE_RESOLUTION_HZ,
        .period_ticks = SERVO_TIMEBASE_PERIOD,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
    };
    ESP_ERROR_CHECK(mcpwm_new_timer(&timer_config, &timer));

    mcpwm_oper_handle_t oper = NULL;
    mcpwm_operator_config_t operator_config = {
        .group_id = 0, // operator must be in the same group to the timer
    };
    ESP_ERROR_CHECK(mcpwm_new_operator(&operator_config, &oper));

    ESP_LOGI(TAG, "Connect timer and operator");
    ESP_ERROR_CHECK(mcpwm_operator_connect_timer(oper, timer));

    ESP_LOGI(TAG, "Create comparators and generators from the operator");
    mcpwm_comparator_config_t comparator_config = {
        .flags.update_cmp_on_tez = true,
    };
    
    // Create comparator for rotation servo
    ESP_ERROR_CHECK(mcpwm_new_comparator(oper, &comparator_config, &rotation_comparator));
    
    // Create comparator for elevation servo
    ESP_ERROR_CHECK(mcpwm_new_comparator(oper, &comparator_config, &elevation_comparator));

    // Create generator for rotation servo
    mcpwm_gen_handle_t rotation_generator = NULL;
    mcpwm_generator_config_t rotation_gen_config = {
        .gen_gpio_num = SERVO_ROTATION_GPIO,
    };
    ESP_ERROR_CHECK(mcpwm_new_generator(oper, &rotation_gen_config, &rotation_generator));
    
    // Create generator for elevation servo
    mcpwm_gen_handle_t elevation_generator = NULL;
    mcpwm_generator_config_t elevation_gen_config = {
        .gen_gpio_num = SERVO_ELEVATION_GPIO,
    };
    ESP_ERROR_CHECK(mcpwm_new_generator(oper, &elevation_gen_config, &elevation_generator));

    // Set initial compare values to center position for both servos
    // Rotation: 90° input → 90° servo, Elevation: 45° input → 45° servo (inverted to middle position)
    ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(rotation_comparator, 
                                                       angle_to_compare(0)));  // Start at 0°
    ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(elevation_comparator, 
                                                       angle_to_compare(0)));  // Start at 0°

    ESP_LOGI(TAG, "Set generator actions on timer and compare events");
    
    // Rotation servo: go high on counter empty
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(rotation_generator,
                                                              MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)));
    // Rotation servo: go low on compare threshold
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(rotation_generator,
                                                                MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, rotation_comparator, MCPWM_GEN_ACTION_LOW)));
    
    // Elevation servo: go high on counter empty
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(elevation_generator,
                                                              MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)));
    // Elevation servo: go low on compare threshold
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(elevation_generator,
                                                                MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, elevation_comparator, MCPWM_GEN_ACTION_LOW)));

    ESP_LOGI(TAG, "Enable and start timer");
    ESP_ERROR_CHECK(mcpwm_timer_enable(timer));
    ESP_ERROR_CHECK(mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP));

    // Simple blocking sweep loop in main context
    float rotation_angle = 0.0f;
    float elevation_angle = 0.0f;
    float rotation_dir = 1.0f;   // +1 increasing, -1 decreasing
    float elevation_dir = 1.0f;

    const float dt = 1.0f / SERVO_UPDATE_RATE_HZ;
    const float step_deg = SWEEP_VELOCITY_DEG_PER_SEC * dt;  // very small increments

    ESP_LOGI(TAG, "Blocking sweep mode: rotation 0-180, elevation 0-90");

    while (1) {
        rotation_angle += rotation_dir * step_deg;
        if (rotation_angle >= ROTATION_MAX_DEGREE) {
            rotation_angle = ROTATION_MAX_DEGREE;
            rotation_dir = -1.0f;
        } else if (rotation_angle <= ROTATION_MIN_DEGREE) {
            rotation_angle = ROTATION_MIN_DEGREE;
            rotation_dir = 1.0f;
        }

        elevation_angle += elevation_dir * step_deg;
        if (elevation_angle >= ELEVATION_MAX_DEGREE) {
            elevation_angle = ELEVATION_MAX_DEGREE;
            elevation_dir = -1.0f;
        } else if (elevation_angle <= ELEVATION_MIN_DEGREE) {
            elevation_angle = ELEVATION_MIN_DEGREE;
            elevation_dir = 1.0f;
        }

        float servo_rotation = map_rotation(rotation_angle);
        float servo_elevation = map_elevation(elevation_angle);

        mcpwm_comparator_set_compare_value(rotation_comparator, angle_to_compare(servo_rotation));
        mcpwm_comparator_set_compare_value(elevation_comparator, angle_to_compare(servo_elevation));

        // Approximate delay using busy-wait based on timer period
        // One PWM period is SERVO_TIMEBASE_PERIOD / SERVO_TIMEBASE_RESOLUTION_HZ seconds
        // We just loop for a fixed small number of periods to approximate dt
        for (int i = 0; i < (int)(SERVO_TIMEBASE_RESOLUTION_HZ * dt / SERVO_TIMEBASE_PERIOD); ++i) {
            __asm__ __volatile__("nop");
        }
    }
}

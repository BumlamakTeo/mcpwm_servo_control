/*
 * SPDX-FileCopyrightText: 2022-2023 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "driver/mcpwm_prelude.h"
#include "driver/usb_serial_jtag.h"
#include "esp_check.h"

static const char *TAG = "servo_control";

#define BUF_SIZE (1024)
#define USB_TASK_STACK_SIZE (4096)

// Please consult the datasheet of your servo before changing the following parameters
#define SERVO_MIN_PULSEWIDTH_US 500  // Minimum pulse width in microsecond
#define SERVO_MAX_PULSEWIDTH_US 2500  // Maximum pulse width in microsecond
#define SERVO_PULSE_MIN_DEGREE  0     // Minimum servo angle (actual servo range)
#define SERVO_PULSE_MAX_DEGREE  180   // Maximum servo angle (actual servo range)

// Input angle ranges
#define ROTATION_MIN_DEGREE    -90   // Rotation input: -90 to 90
#define ROTATION_MAX_DEGREE     90
#define ELEVATION_MIN_DEGREE   -90   // Elevation input: -90 to 0 (reversed mapping)
#define ELEVATION_MAX_DEGREE     0

#define SERVO_ROTATION_GPIO          36        // GPIO for rotation (azimuth) servo
#define SERVO_ELEVATION_GPIO         35        // GPIO for elevation servo
#define SERVO_TIMEBASE_RESOLUTION_HZ 1000000  // 1MHz, 1us per tick
#define SERVO_TIMEBASE_PERIOD        20000    // 20000 ticks, 20ms

// Structure to hold angle commands for both servos
typedef struct {
    float rotation;   // Azimuth angle
    float elevation;  // Elevation angle
} servo_angles_t;

// Queue for passing angle values from USB task to servo task
static QueueHandle_t angle_queue = NULL;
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
    // Map -90 to 90 input range to 0 to 180 servo range
    float clamped = input_angle;
    if (clamped < ROTATION_MIN_DEGREE) clamped = ROTATION_MIN_DEGREE;
    if (clamped > ROTATION_MAX_DEGREE) clamped = ROTATION_MAX_DEGREE;
    
    // Linear mapping: -90→0, 0→90, 90→180
    return (clamped - ROTATION_MIN_DEGREE) * (SERVO_PULSE_MAX_DEGREE - SERVO_PULSE_MIN_DEGREE) / 
           (ROTATION_MAX_DEGREE - ROTATION_MIN_DEGREE) + SERVO_PULSE_MIN_DEGREE;
}

static inline float map_elevation(float input_angle)
{
    // Map -90 to 0 input range to 90 to 0 servo range (reversed)
    float clamped = input_angle;
    if (clamped < ELEVATION_MIN_DEGREE) clamped = ELEVATION_MIN_DEGREE;
    if (clamped > ELEVATION_MAX_DEGREE) clamped = ELEVATION_MAX_DEGREE;
    
    // Reversed mapping: -90→90, 0→0
    return -clamped;  // Simple reversal since ranges are symmetric
}

static void usb_rx_task(void *arg)
{
    // Configure USB SERIAL JTAG
    usb_serial_jtag_driver_config_t usb_serial_jtag_config = {
        .rx_buffer_size = BUF_SIZE,
        .tx_buffer_size = BUF_SIZE,
    };

    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb_serial_jtag_config));
    ESP_LOGI(TAG, "USB_SERIAL_JTAG init done");

    // Buffer for incoming data
    uint8_t *data = (uint8_t *) malloc(BUF_SIZE);
    if (data == NULL) {
        ESP_LOGE(TAG, "Failed to allocate memory for USB buffer");
        vTaskDelete(NULL);
        return;
    }

    char line_buffer[128];
    int line_pos = 0;

    while (1) {
        // Increased timeout and yield to avoid watchdog timeout
        int len = usb_serial_jtag_read_bytes(data, BUF_SIZE - 1, 100 / portTICK_PERIOD_MS);

        if (len > 0) {
            // Process received bytes
            for (int i = 0; i < len; i++) {
                char c = (char)data[i];
                
                // Handle line endings
                if (c == '\n' || c == '\r') {
                    if (line_pos > 0) {
                        line_buffer[line_pos] = '\0';
                        
                        // Parse the angle values (format: "rotation,elevation")
                        servo_angles_t angles;
                        char *token = strtok(line_buffer, ",");
                        
                        if (token != NULL) {
                            angles.rotation = atof(token);
                            token = strtok(NULL, ",");
                            
                            if (token != NULL) {
                                angles.elevation = atof(token);
                            } else {
                                // If only one value, use it for rotation, keep elevation at 0
                                angles.elevation = 0.0f;
                            }
                        } else {
                            // Invalid format
                            line_pos = 0;
                            continue;
                        }
                        
                        // Clamp angles to valid range
                        if (angles.rotation < ROTATION_MIN_DEGREE) {
                            angles.rotation = ROTATION_MIN_DEGREE;
                        } else if (angles.rotation > ROTATION_MAX_DEGREE) {
                            angles.rotation = ROTATION_MAX_DEGREE;
                        }
                        
                        if (angles.elevation < ELEVATION_MIN_DEGREE) {
                            angles.elevation = ELEVATION_MIN_DEGREE;
                        } else if (angles.elevation > ELEVATION_MAX_DEGREE) {
                            angles.elevation = ELEVATION_MAX_DEGREE;
                        }
                        
                        // Send to queue (overwrite if full to avoid jitter from old data)
                        if (xQueueSend(angle_queue, &angles, 0) != pdTRUE) {
                            // Queue full, reset and send (discard old data)
                            xQueueReset(angle_queue);
                            xQueueSend(angle_queue, &angles, 0);
                        }
                        
                        ESP_LOGI(TAG, "Received angles - Rotation: %.2f, Elevation: %.2f", 
                                angles.rotation, angles.elevation);
                        line_pos = 0;
                    }
                } else if (line_pos < sizeof(line_buffer) - 1) {
                    // Add character to buffer
                    line_buffer[line_pos++] = c;
                }
            }
        } else {
            // No data received, yield to other tasks to prevent watchdog timeout
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }

    free(data);
    vTaskDelete(NULL);
}

static void servo_control_task(void *arg)
{
    servo_angles_t angles;
    servo_angles_t current_angles = {0.0f, -45.0f};  // Start at center: rotation=0 (90°), elevation=-45 (45°)
    char response[128];
    
    // Set initial position
    float servo_rotation = map_rotation(current_angles.rotation);
    float servo_elevation = map_elevation(current_angles.elevation);
    mcpwm_comparator_set_compare_value(rotation_comparator, angle_to_compare(servo_rotation));
    mcpwm_comparator_set_compare_value(elevation_comparator, angle_to_compare(servo_elevation));
    
    while (1) {
        // Non-blocking queue receive with short timeout to reduce jitter
        if (xQueueReceive(angle_queue, &angles, pdMS_TO_TICKS(5)) == pdTRUE) {
            // Validate angles
            if (angles.rotation < ROTATION_MIN_DEGREE || angles.rotation > ROTATION_MAX_DEGREE ||
                angles.elevation < ELEVATION_MIN_DEGREE || angles.elevation > ELEVATION_MAX_DEGREE) {
                
                int len = snprintf(response, sizeof(response), 
                                 "ERROR: Invalid angles R=%.2f E=%.2f (R: %.0f to %.0f, E: %.0f to %.0f)\n",
                                 angles.rotation, angles.elevation,
                                 (float)ROTATION_MIN_DEGREE, (float)ROTATION_MAX_DEGREE,
                                 (float)ELEVATION_MIN_DEGREE, (float)ELEVATION_MAX_DEGREE);
                usb_serial_jtag_write_bytes(response, len, pdMS_TO_TICKS(10));
                continue;
            }
            
            // Map input angles to servo angles
            servo_rotation = map_rotation(angles.rotation);
            servo_elevation = map_elevation(angles.elevation);
            
            // Update servo positions
            esp_err_t err_rot = mcpwm_comparator_set_compare_value(rotation_comparator, 
                                                                    angle_to_compare(servo_rotation));
            esp_err_t err_elev = mcpwm_comparator_set_compare_value(elevation_comparator, 
                                                                     angle_to_compare(servo_elevation));
            
            if (err_rot == ESP_OK && err_elev == ESP_OK) {
                current_angles = angles;
                
                // Send acknowledgment with actual input angles received
                int len = snprintf(response, sizeof(response), 
                                 "ACK: rotation=%.2f elevation=%.2f\n",
                                 angles.rotation, angles.elevation);
                usb_serial_jtag_write_bytes(response, len, pdMS_TO_TICKS(10));
            } else {
                int len = snprintf(response, sizeof(response), 
                                 "ERROR: Failed to set angles R=%.2f E=%.2f, current R=%.2f E=%.2f\n",
                                 angles.rotation, angles.elevation, 
                                 current_angles.rotation, current_angles.elevation);
                usb_serial_jtag_write_bytes(response, len, pdMS_TO_TICKS(10));
            }
        } else {
            // No new data - just maintain current position
            // This prevents blocking and allows smooth updates
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }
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
    // Rotation: 0° input → 90° servo, Elevation: -45° input → 45° servo
    ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(rotation_comparator, 
                                                       angle_to_compare(90)));  // Center
    ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(elevation_comparator, 
                                                       angle_to_compare(45)));  // Center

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

    // Create queue for angle values (size 1 to always use most recent value)
    angle_queue = xQueueCreate(1, sizeof(servo_angles_t));
    if (angle_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create angle queue");
        return;
    }

    // Create tasks
    xTaskCreate(usb_rx_task, "usb_rx_task", USB_TASK_STACK_SIZE, NULL, 10, NULL);
    xTaskCreate(servo_control_task, "servo_control_task", 4096, NULL, 11, NULL);
    
    ESP_LOGI(TAG, "System ready - send angle values (rotation,elevation) via USB Serial JTAG");
}

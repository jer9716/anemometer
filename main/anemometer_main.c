#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "esp_system.h"
#include "freertos/ringbuf.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include <stdatomic.h>

// ─── Constants ───────────────────────────────────────────────────────────────

#define HALL_EFFECT_GPIO        GPIO_NUM_34 //GPIO used for Hall effect to detect RPM
#define UART_PORT               UART_NUM_0  //UART port used for bidirectional communication to PC
#define UART_BAUD               115200      //UART Baud Rate
#define UART_TX_PIN             GPIO_NUM_1  //UART Tx Pin
#define UART_RX_PIN             GPIO_NUM_3  //UART Rx Pin
#define UART_RX_BUF             1024        //Incoming message buffer
#define UART_RX_LINE_BUF        128         //Buffer to accumulate commands for parsing
#define SM_QUEUE_DEPTH          16          //State machine event queue
#define EVENT_LOG_QUEUE_DEPTH   32          //Queue to fill up with system events to transmit over UART
#define TELEM_RINGBUF_BYTES     4096        //Queue for storing telelmetry to transmit over UART
#define LOG_MSG_MAX_LEN         128         //Used to create the character array for system event log messages
#define TELEM_MSG_MAX_LEN       128         //Used to create the character array for telemetry messages
#define MAGNETS_PER_REV         1           //Let's me adjust RPM calculation based on how many magnets are on anemometer
#define CAL_SPD0                5.0f        // reference wind speed for cal point 0 (m/s)
#define CAL_SPD1                12.0f       // reference wind speed for cal point 1 (m/s)
#define CAL_SPD2                22.0f       // reference wind speed for cal point 2 (m/s)
#define DEFAULT_CAL_RPM0        50.0f       // placeholder RPM at CAL_SPD0 — replace with measured value
#define DEFAULT_CAL_RPM1        120.0f      // placeholder RPM at CAL_SPD1 — replace with measured value
#define DEFAULT_CAL_RPM2        205.0f      // placeholder RPM at CAL_SPD2 — replace with measured value
#define RPM_CALC_INTERVAL_MS    1000        //Controls how long we wait between calculating RPM
#define NVS_NAMESPACE           "anemometer"
#define WIND_ALERT_MS           20.0f       // ~45 mph — NWS High Wind Warning threshold
#define WIND_CLEAR_MS           15.0f       // ~34 mph — hysteresis before clearing alert
#define GUST_HISTORY            5           // samples used to compute pre-gust floor
#define GUST_RISE_MS            4.0f        // speed must rise >= this above floor to arm
#define GUST_FALL_MS            3.0f        // speed must then fall >= this from peak to fire
#define GUST_COOLDOWN_S         20          // seconds between gust events
#define GUST_QUEUE_DEPTH        16          // wind speed samples buffered for gust_task
#define CPU_STATS_INTERVAL_MS   5000        // how often to push system stats
#define CPU_TASK_MAX            16          // max tasks tracked for per-task CPU stats

// ─── Event group bits ────────────────────────────────────────────────────────

#define BIT_MEASURING   (1 << 0)
#define BIT_ALERT       (1 << 1)

// ─── State enum ──────────────────────────────────────────────────────────────

typedef enum {
    STATE_POWER_ON,
    STATE_MEASURING,
    STATE_ALERT,
    STATE_ERROR,
} sys_state_t;

// ─── Event enum ──────────────────────────────────────────────────────────────

typedef enum {
    EVT_POST_COMPLETE,
    EVT_POST_FAILED,
    EVT_WIND_ALERT,
    EVT_WIND_CLEAR,
    EVT_FORCE_STATE,
} sm_event_type_t;

// ─── Event log type enum ─────────────────────────────────────────────────────

typedef enum {
    ELOG_SYSTEM_INIT,
    ELOG_POST_STARTED,
    ELOG_CAL_LOADED,
    ELOG_CAL_DEFAULTS,
    ELOG_POST_COMPLETE,
    ELOG_STATE_CHANGE,
    ELOG_STATE_INJECTED,
    ELOG_WIND_ALERT,
    ELOG_WIND_CLEAR,
    ELOG_GUST_DETECTED,
    ELOG_CAL_UPDATED,
    ELOG_CAL_SAVED,
    ELOG_INVALID_CMD,
} event_log_type_t;

// ─── State machine event ─────────────────────────────────────────────────────

typedef struct {
    sm_event_type_t type;
    union {
        sys_state_t force_state;    // payload for EVT_FORCE_STATE
    } data;
} sm_event_t;

// ─── Operational data ────────────────────────────────────────────────────────

typedef struct {
    float    wind_speed_ms;
    float    rpm;
    uint32_t pulse_count;
    float    cal_rpm0;
    float    cal_rpm1;
    float    cal_rpm2;
} operational_data_t;

// ─── Event log message ───────────────────────────────────────────────────────

typedef struct {
    char text[LOG_MSG_MAX_LEN];
} log_msg_t;

// ─── Globals ─────────────────────────────────────────────────────────────────

static QueueHandle_t      s_sm_queue;
static QueueHandle_t      s_event_log_queue;
static QueueHandle_t      s_gust_queue;
static RingbufHandle_t    s_telem_uart_rb;
static operational_data_t s_op_data;
static SemaphoreHandle_t  s_op_data_mutex;
static EventGroupHandle_t s_event_group;
static SemaphoreHandle_t  s_hall_semaphore;

static atomic_uint_fast32_t s_telem_uart_seq;
static atomic_uint_fast32_t s_event_seq;

// ─── Helpers ─────────────────────────────────────────────────────────────────

static void telem_push(const char *data)
{
    char buf[TELEM_MSG_MAX_LEN];
    unsigned int n = (unsigned int)atomic_fetch_add(&s_telem_uart_seq, 1);
    int len = snprintf(buf, sizeof(buf), "[TELEM] #%06u %s\r\n", n, data);
    xRingbufferSend(s_telem_uart_rb, buf, (size_t)len, pdMS_TO_TICKS(10));
}

static const char *state_name(sys_state_t s)
{
    switch (s) {
        case STATE_POWER_ON:  return "POWER_ON";
        case STATE_MEASURING: return "MEASURING";
        case STATE_ALERT:     return "ALERT";
        case STATE_ERROR:     return "ERROR";
        default:                return "UNKNOWN";
    }
}

static const char *event_type_str(event_log_type_t t)
{
    switch (t) {
        case ELOG_SYSTEM_INIT:    return "SYSTEM_INIT";
        case ELOG_POST_STARTED:   return "POST_STARTED";
        case ELOG_CAL_LOADED:     return "CAL_LOADED";
        case ELOG_CAL_DEFAULTS:   return "CAL_DEFAULTS";
        case ELOG_POST_COMPLETE:  return "POST_COMPLETE";
        case ELOG_STATE_CHANGE:   return "STATE_CHANGE";
        case ELOG_STATE_INJECTED: return "STATE_INJECTED";
        case ELOG_WIND_ALERT:     return "WIND_ALERT";
        case ELOG_WIND_CLEAR:     return "WIND_CLEAR";
        case ELOG_GUST_DETECTED:  return "GUST_DETECTED";
        case ELOG_CAL_UPDATED:    return "CAL_UPDATED";
        case ELOG_CAL_SAVED:      return "CAL_SAVED";
        case ELOG_INVALID_CMD:    return "INVALID_CMD";
        default:                  return "UNKNOWN";
    }
}

static void event_push(event_log_type_t type, const char *detail)
{
    log_msg_t msg;
    unsigned int n = (unsigned int)atomic_fetch_add(&s_event_seq, 1);
    snprintf(msg.text, sizeof(msg.text), "[EVENT] #%06u %s: %s\r\n",
             n, event_type_str(type), detail);
    xQueueSend(s_event_log_queue, &msg, pdMS_TO_TICKS(10));
}

// ─── Hall effect ISR ─────────────────────────────────────────────────────────

static void IRAM_ATTR hall_effect_isr(void *arg)
{
    BaseType_t woken = pdFALSE;

    //Check if any task is waiting for the semaphore. Technically sensor_task always should be because the sensor would have to spin
    //wildly fast for it not to be. Practically speaking, woken should always return true.
    xSemaphoreGiveFromISR(s_hall_semaphore, &woken);

    //Instead of returning to whatever task was just running, perform a context switch after leaving ISR. since sensor_task has such a high
    //priority, it should immediately run.
    portYIELD_FROM_ISR(woken);
}

// ---- Tasks ---------------------------------------------------------

//---------------------------------------------------------------------
//Task Name: post_task
//Brief: Retrieves calibration information from NVM. We have default values if this fails.
//Post is sort of a misnomer of a name, but I picked it and now I'm too lazy to change it.
//---------------------------------------------------------------------
static void post_task(void *arg)
{
    //Load default cal points and try to get cal. points from NVM
    event_push(ELOG_POST_STARTED, "running checks");
    float rpm0 = DEFAULT_CAL_RPM0, rpm1 = DEFAULT_CAL_RPM1, rpm2 = DEFAULT_CAL_RPM2;
    char detail[64];
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        size_t sz = sizeof(float);
        nvs_get_blob(h, "cal_rpm0", &rpm0, &sz); sz = sizeof(float);
        nvs_get_blob(h, "cal_rpm1", &rpm1, &sz); sz = sizeof(float);
        nvs_get_blob(h, "cal_rpm2", &rpm2, &sz);
        nvs_close(h);
        snprintf(detail, sizeof(detail), "rpm0=%.2f rpm1=%.2f rpm2=%.2f",
                 (double)rpm0, (double)rpm1, (double)rpm2);
        event_push(ELOG_CAL_LOADED, detail);
    } else {
        event_push(ELOG_CAL_DEFAULTS, "NVS not found");
    }

    //Push cal values to operational state
    xSemaphoreTake(s_op_data_mutex, portMAX_DELAY);
    s_op_data.cal_rpm0 = rpm0;
    s_op_data.cal_rpm1 = rpm1;
    s_op_data.cal_rpm2 = rpm2;
    xSemaphoreGive(s_op_data_mutex);

    //Emit even to state machine
    event_push(ELOG_POST_COMPLETE, "OK");
    sm_event_t evt = { .type = EVT_POST_COMPLETE };
    xQueueSend(s_sm_queue, &evt, portMAX_DELAY);
    
    //This is fun, the task can delete itself!
    vTaskDelete(NULL);
}

//Processes
static void state_machine_task(void *arg)
{
    // Enter STATE_POWER_ON: spawn self-deleting POST task
    xTaskCreate(post_task, "post", 4096, NULL, 6, NULL);

    sys_state_t state = STATE_POWER_ON;
    sm_event_t evt;
    for (;;) {
        xQueueReceive(s_sm_queue, &evt, portMAX_DELAY);

        if (evt.type == EVT_FORCE_STATE) {
            state = evt.data.force_state;
            xEventGroupClearBits(s_event_group, BIT_MEASURING | BIT_ALERT);
            switch (state) {
                case STATE_MEASURING: xEventGroupSetBits(s_event_group, BIT_MEASURING); break;
                case STATE_ALERT:     xEventGroupSetBits(s_event_group, BIT_ALERT);     break;
                default: break;
            }
            event_push(ELOG_STATE_INJECTED, state_name(state));
            continue;
        }

        switch (state) {
            case STATE_POWER_ON:
                if (evt.type == EVT_POST_COMPLETE) {
                    state = STATE_MEASURING;
                    xEventGroupSetBits(s_event_group, BIT_MEASURING);
                    event_push(ELOG_STATE_CHANGE, "POWER_ON -> MEASURING");
                }
                break;

            case STATE_MEASURING:
                if (evt.type == EVT_WIND_ALERT) {
                    state = STATE_ALERT;
                    xEventGroupClearBits(s_event_group, BIT_MEASURING);
                    xEventGroupSetBits(s_event_group, BIT_ALERT);
                    event_push(ELOG_STATE_CHANGE, "MEASURING -> ALERT");
                }
                break;

            case STATE_ALERT:
                if (evt.type == EVT_WIND_CLEAR) {
                    state = STATE_MEASURING;
                    xEventGroupClearBits(s_event_group, BIT_ALERT);
                    xEventGroupSetBits(s_event_group, BIT_MEASURING);
                    event_push(ELOG_STATE_CHANGE, "ALERT -> MEASURING");
                }
                break;

            default:
                break;
        }
    }
}

static void sensor_task(void *arg)
{
    for (;;) {
        xSemaphoreTake(s_hall_semaphore, portMAX_DELAY);
        xSemaphoreTake(s_op_data_mutex, portMAX_DELAY);
        s_op_data.pulse_count++;
        xSemaphoreGive(s_op_data_mutex);
    }
}

static void nvs_write_cal(float rpm0, float rpm1, float rpm2)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_blob(h, "cal_rpm0", &rpm0, sizeof(float));
    nvs_set_blob(h, "cal_rpm1", &rpm1, sizeof(float));
    nvs_set_blob(h, "cal_rpm2", &rpm2, sizeof(float));
    nvs_commit(h);
    nvs_close(h);
    char cal_detail[64];
    snprintf(cal_detail, sizeof(cal_detail), "rpm0=%.2f rpm1=%.2f rpm2=%.2f",
             (double)rpm0, (double)rpm1, (double)rpm2);
    event_push(ELOG_CAL_SAVED, cal_detail);
}

static void rpm_calc_task(void *arg)
{
    uint32_t last_pulse_count  = 0;
    bool     wind_alert_active = false;

    for (;;) {
        // Run while measuring or in alert
        xEventGroupWaitBits(s_event_group,
                            BIT_MEASURING | BIT_ALERT,
                            pdFALSE, pdFALSE, portMAX_DELAY);
        vTaskDelay(pdMS_TO_TICKS(RPM_CALC_INTERVAL_MS));

        xSemaphoreTake(s_op_data_mutex, portMAX_DELAY);
        uint32_t current_pulses = s_op_data.pulse_count;
        float cal_rpm0 = s_op_data.cal_rpm0;
        float cal_rpm1 = s_op_data.cal_rpm1;
        float cal_rpm2 = s_op_data.cal_rpm2;
        xSemaphoreGive(s_op_data_mutex);

        uint32_t delta = current_pulses - last_pulse_count;
        last_pulse_count = current_pulses;

        float rpm = (float)delta * (60000.0f / RPM_CALC_INTERVAL_MS) / MAGNETS_PER_REV;
        float wind_speed;
        if (rpm < cal_rpm1) {
            float t = (rpm - cal_rpm0) / (cal_rpm1 - cal_rpm0);
            wind_speed = CAL_SPD0 + t * (CAL_SPD1 - CAL_SPD0);
        } else {
            float t = (rpm - cal_rpm1) / (cal_rpm2 - cal_rpm1);
            wind_speed = CAL_SPD1 + t * (CAL_SPD2 - CAL_SPD1);
        }

        xSemaphoreTake(s_op_data_mutex, portMAX_DELAY);
        s_op_data.rpm           = rpm;
        s_op_data.wind_speed_ms = wind_speed;
        xSemaphoreGive(s_op_data_mutex);

        char msg[TELEM_MSG_MAX_LEN];
        snprintf(msg, sizeof(msg), "rpm=%.2f speed=%.3f pulses=%lu cal_rpm0=%.2f cal_rpm1=%.2f cal_rpm2=%.2f",
                 rpm, wind_speed, (unsigned long)current_pulses,
                 (double)cal_rpm0, (double)cal_rpm1, (double)cal_rpm2);
        telem_push(msg);
        xQueueSend(s_gust_queue, &wind_speed, 0);

        EventBits_t bits = xEventGroupGetBits(s_event_group);
        wind_alert_active = (bits & BIT_ALERT) != 0;
        if ((bits & BIT_MEASURING) && !wind_alert_active && wind_speed >= WIND_ALERT_MS) {
            wind_alert_active = true;
            char wind_detail[48];
            snprintf(wind_detail, sizeof(wind_detail), "speed=%.2f m/s threshold=%.1f m/s",
                     (double)wind_speed, (double)WIND_ALERT_MS);
            event_push(ELOG_WIND_ALERT, wind_detail);
            sm_event_t evt = { .type = EVT_WIND_ALERT };
            xQueueSend(s_sm_queue, &evt, pdMS_TO_TICKS(10));
        } else if ((bits & BIT_ALERT) && wind_alert_active && wind_speed < WIND_CLEAR_MS) {
            wind_alert_active = false;
            char wind_detail[48];
            snprintf(wind_detail, sizeof(wind_detail), "speed=%.2f m/s threshold=%.1f m/s",
                     (double)wind_speed, (double)WIND_CLEAR_MS);
            event_push(ELOG_WIND_CLEAR, wind_detail);
            sm_event_t evt = { .type = EVT_WIND_CLEAR };
            xQueueSend(s_sm_queue, &evt, pdMS_TO_TICKS(10));
        }

    }
}

static void gust_task(void *arg)
{
    float gust_hist[GUST_HISTORY] = {0};
    int   gust_hist_idx           = 0;
    int   gust_samples            = 0;
    bool  gust_armed              = false;
    float gust_peak               = 0.0f;
    int   gust_cooldown           = 0;

    float wind_speed;
    for (;;) {
        xQueueReceive(s_gust_queue, &wind_speed, portMAX_DELAY);

        //circular buffer implemented using modulo to warp around.
        gust_hist[gust_hist_idx] = wind_speed;
        gust_hist_idx = (gust_hist_idx + 1) % GUST_HISTORY;

        //count how many samples we've collected so far
        //Don't try to run the algorithm until we have atleast 5 samples
        if (gust_samples < GUST_HISTORY) gust_samples++;
        if (gust_samples < GUST_HISTORY) continue;

        //Don't run the algorithm until the cooldown is over
        if (gust_cooldown > 0) {
            gust_cooldown--;
            continue;
        }

        //Find the smallest of the last 5 samples.
        float floor_speed = gust_hist[0];
        for (int i = 1; i < GUST_HISTORY; i++)
            if (gust_hist[i] < floor_speed) floor_speed = gust_hist[i];

        //If we haven't armed the current windspeed is greater than the current floor plus
        //GUST_RISE_MS, then arm the gust detection.
        if (!gust_armed && wind_speed >= floor_speed + GUST_RISE_MS) {
            gust_armed = true;
            gust_peak  = wind_speed;
        }
        if (gust_armed) {
            //Track the peak and once we fall GUST_FALL_MS below the peak, log the gust.
            if (wind_speed > gust_peak) gust_peak = wind_speed;
            if (gust_peak - wind_speed >= GUST_FALL_MS) {
                char gust_detail[48];
                snprintf(gust_detail, sizeof(gust_detail), "peak=%.1f m/s floor=%.1f m/s",
                         (double)gust_peak, (double)floor_speed);
                event_push(ELOG_GUST_DETECTED, gust_detail);
                gust_armed    = false;
                gust_cooldown = GUST_COOLDOWN_S;
            }
        }
    }
}

static void uart_rx_task(void *arg)
{
    uint8_t byte;
    char line[UART_RX_LINE_BUF];
    int pos = 0;

    for (;;) {
        if (uart_read_bytes(UART_PORT, &byte, 1, pdMS_TO_TICKS(100)) <= 0)
            continue;

        if (byte == '\n' || byte == '\r') {
            if (pos == 0) continue;
            line[pos] = '\0';
            pos = 0;

            char *colon = strchr(line, ':');
            if (!colon) continue;
            *colon = '\0';
            char *field = line;
            char *value = colon + 1;

            if (strcmp(field, "rpm") == 0) {
                xSemaphoreTake(s_op_data_mutex, portMAX_DELAY);
                s_op_data.rpm = strtof(value, NULL);
                xSemaphoreGive(s_op_data_mutex);
            } else if (strcmp(field, "speed") == 0) {
                xSemaphoreTake(s_op_data_mutex, portMAX_DELAY);
                s_op_data.wind_speed_ms = strtof(value, NULL);
                xSemaphoreGive(s_op_data_mutex);
            } else if (strcmp(field, "pulses") == 0) {
                xSemaphoreTake(s_op_data_mutex, portMAX_DELAY);
                s_op_data.pulse_count = (uint32_t)strtoul(value, NULL, 10);
                xSemaphoreGive(s_op_data_mutex);
            } else if (strcmp(field, "cal_rpm0") == 0) {
                xSemaphoreTake(s_op_data_mutex, portMAX_DELAY);
                s_op_data.cal_rpm0 = strtof(value, NULL);
                float r0 = s_op_data.cal_rpm0, r1 = s_op_data.cal_rpm1, r2 = s_op_data.cal_rpm2;
                xSemaphoreGive(s_op_data_mutex);
                char upd_detail[32];
                snprintf(upd_detail, sizeof(upd_detail), "cal_rpm0=%.2f", (double)r0);
                event_push(ELOG_CAL_UPDATED, upd_detail);
                nvs_write_cal(r0, r1, r2);
            } else if (strcmp(field, "cal_rpm1") == 0) {
                xSemaphoreTake(s_op_data_mutex, portMAX_DELAY);
                s_op_data.cal_rpm1 = strtof(value, NULL);
                float r0 = s_op_data.cal_rpm0, r1 = s_op_data.cal_rpm1, r2 = s_op_data.cal_rpm2;
                xSemaphoreGive(s_op_data_mutex);
                char upd_detail[32];
                snprintf(upd_detail, sizeof(upd_detail), "cal_rpm1=%.2f", (double)r1);
                event_push(ELOG_CAL_UPDATED, upd_detail);
                nvs_write_cal(r0, r1, r2);
            } else if (strcmp(field, "cal_rpm2") == 0) {
                xSemaphoreTake(s_op_data_mutex, portMAX_DELAY);
                s_op_data.cal_rpm2 = strtof(value, NULL);
                float r0 = s_op_data.cal_rpm0, r1 = s_op_data.cal_rpm1, r2 = s_op_data.cal_rpm2;
                xSemaphoreGive(s_op_data_mutex);
                char upd_detail[32];
                snprintf(upd_detail, sizeof(upd_detail), "cal_rpm2=%.2f", (double)r2);
                event_push(ELOG_CAL_UPDATED, upd_detail);
                nvs_write_cal(r0, r1, r2);
            } else if (strcmp(field, "state") == 0) {
                sys_state_t target;
                bool valid = true;
                if      (strcmp(value, "measuring")   == 0) target = STATE_MEASURING;
                else if (strcmp(value, "alert")       == 0) target = STATE_ALERT;
                else if (strcmp(value, "error")       == 0) target = STATE_ERROR;
                else valid = false;

                if (valid) {
                    sm_event_t evt = { .type = EVT_FORCE_STATE,
                                       .data.force_state = target };
                    xQueueSend(s_sm_queue, &evt, pdMS_TO_TICKS(10));
                } else {
                    event_push(ELOG_INVALID_CMD, value);
                }
            } else {
                event_push(ELOG_INVALID_CMD, field);
            }
        } else {
            if (pos < UART_RX_LINE_BUF - 1)
                line[pos++] = (char)byte;
        }
    }
}

static void uart_output_task(void *arg)
{
    for (;;) {
        log_msg_t event;
        while (xQueueReceive(s_event_log_queue, &event, 0) == pdTRUE) {
            printf("%s", event.text);
        }

        size_t item_size;
        char *item = xRingbufferReceive(s_telem_uart_rb, &item_size, 0);
        if (item != NULL) {
            fwrite(item, 1, item_size, stdout);
            fflush(stdout);
            vRingbufferReturnItem(s_telem_uart_rb, item);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static void cpu_stats_task(void *arg)
{
    static TaskStatus_t s_task_arr[CPU_TASK_MAX];
    char msg[TELEM_MSG_MAX_LEN];
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(CPU_STATS_INTERVAL_MS));

        uint32_t uptime_s  = xTaskGetTickCount() / configTICK_RATE_HZ;
        uint32_t free_heap = esp_get_free_heap_size();
        uint32_t min_heap  = esp_get_minimum_free_heap_size();
        UBaseType_t n_tasks = uxTaskGetNumberOfTasks();

        snprintf(msg, sizeof(msg), "[STATS] up=%lus free=%lub min=%lub tasks=%u",
                 (unsigned long)uptime_s, (unsigned long)free_heap,
                 (unsigned long)min_heap, (unsigned int)n_tasks);
        telem_push(msg);

#if CONFIG_FREERTOS_USE_TRACE_FACILITY
        uint32_t total_rt = 0;
        UBaseType_t actual = uxTaskGetSystemState(s_task_arr, CPU_TASK_MAX, &total_rt);
        for (UBaseType_t i = 0; i < actual; i++) {
            uint32_t pct = 0;
#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
            if (total_rt > 0)
                pct = (uint32_t)((uint64_t)s_task_arr[i].ulRunTimeCounter * 100 / total_rt);
#endif
            snprintf(msg, sizeof(msg), "[TASK] name=%s cpu=%lu%% hwm=%u",
                     s_task_arr[i].pcTaskName, (unsigned long)pct,
                     (unsigned int)s_task_arr[i].usStackHighWaterMark);
            telem_push(msg);
        }
#endif /* CONFIG_FREERTOS_USE_TRACE_FACILITY */
    }
}

// ─── Initialization ──────────────────────────────────────────────────────────

static void create_sync_primitives(void)
{
    s_sm_queue        = xQueueCreate(SM_QUEUE_DEPTH,        sizeof(sm_event_t));
    s_event_log_queue = xQueueCreate(EVENT_LOG_QUEUE_DEPTH, sizeof(log_msg_t));
    s_gust_queue      = xQueueCreate(GUST_QUEUE_DEPTH,      sizeof(float));
    s_telem_uart_rb   = xRingbufferCreate(TELEM_RINGBUF_BYTES, RINGBUF_TYPE_NOSPLIT);
    s_op_data_mutex   = xSemaphoreCreateMutex();
    s_event_group     = xEventGroupCreate();
    s_hall_semaphore  = xSemaphoreCreateBinary();

    configASSERT(s_sm_queue);
    configASSERT(s_event_log_queue);
    configASSERT(s_gust_queue);
    configASSERT(s_telem_uart_rb);
    configASSERT(s_op_data_mutex);
    configASSERT(s_event_group);
    configASSERT(s_hall_semaphore);
}

static void configure_uart(void)
{
    uart_config_t cfg = {
        .baud_rate  = UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
    };
    ESP_ERROR_CHECK(uart_param_config(UART_PORT, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(UART_PORT, UART_TX_PIN, UART_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    // TX buf=0 (direct write), no event queue — RX only
    ESP_ERROR_CHECK(uart_driver_install(UART_PORT, UART_RX_BUF, 0, 0, NULL, 0));
}

static void configure_hall_gpio(void)
{
    gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << HALL_EFFECT_GPIO),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_NEGEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&cfg));
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_isr_handler_add(HALL_EFFECT_GPIO, hall_effect_isr, NULL));
}

static void create_tasks(void)
{
    xTaskCreate(state_machine_task, "sm",        4096, NULL, 10, NULL);
    xTaskCreate(sensor_task,        "sensor",    2048, NULL,  9, NULL);
    xTaskCreate(uart_rx_task,       "uart_rx",   4096, NULL,  8, NULL);
    xTaskCreate(rpm_calc_task,      "rpm_calc",  4096, NULL,  5, NULL);
    xTaskCreate(gust_task,          "gust",      2048, NULL,  4, NULL);
    xTaskCreate(uart_output_task,   "uart_out",  4096, NULL,  3, NULL);
    xTaskCreate(cpu_stats_task,     "cpu_stats", 2048, NULL,  1, NULL);
    // post_task is spawned by state_machine_task on entry to STATE_POWER_ON
}

// ─── Entry point ─────────────────────────────────────────────────────────────

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    create_sync_primitives();
    configure_uart();
    configure_hall_gpio();
    create_tasks();

    event_push(ELOG_SYSTEM_INIT, "all tasks running");
}

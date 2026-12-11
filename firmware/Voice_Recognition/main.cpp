#include "cyhal.h"
#include "cybsp.h"
#include "cy_retarget_io.h"

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "edge-impulse-sdk/classifier/ei_run_classifier.h"

extern "C" {
#include "wiced_bt_gatt.h"
#include "wiced_bt_stack.h"
#include "wiced_bt_dev.h"
#include "cybt_platform_trace.h"
#include "wiced_memory.h"
#include "cybsp_bt_config.h"
#include "GeneratedSource/cycfg_gatt_db.h"
#include "GeneratedSource/cycfg_bt_settings.h"
#include "GeneratedSource/cycfg_gap.h"

static inline void print_bd_address(const uint8_t *bda)
{
    if (bda != nullptr)
    {
        printf("%02X:%02X:%02X:%02X:%02X:%02X\r\n",
               bda[5], bda[4], bda[3], bda[2], bda[1], bda[0]);
    }
}

static inline const char *get_bt_advert_mode_name(wiced_bt_ble_advert_mode_t mode)
{
    switch (mode)
    {
        case BTM_BLE_ADVERT_OFF:             return "OFF";
        case BTM_BLE_ADVERT_DIRECTED_HIGH:   return "DIRECTED_HIGH";
        case BTM_BLE_ADVERT_DIRECTED_LOW:    return "DIRECTED_LOW";
        case BTM_BLE_ADVERT_UNDIRECTED_HIGH: return "UNDIRECTED_HIGH";
        case BTM_BLE_ADVERT_UNDIRECTED_LOW:  return "UNDIRECTED_LOW";
        default:                             return "UNKNOWN";
    }
}

static inline const char *get_bt_gatt_status_name(wiced_bt_gatt_status_t status)
{
    return (status == WICED_BT_GATT_SUCCESS) ? "WICED_BT_GATT_SUCCESS" : "GATT_STATUS_ERR";
}

static inline const char *get_btm_event_name(wiced_bt_management_evt_t event)
{
    (void)event;
    return "BTM_EVT";
}

static inline const char *get_bt_gatt_disconn_reason_name(wiced_bt_gatt_disconn_reason_t reason)
{
    (void)reason;
    return "DISCONN";
}
}

using namespace ei;

/*******************************************************************************
* Macros & Constants
********************************************************************************/
#define SAMPLE_RATE_HZ              16000u
#define DECIMATION_RATE             64u
#define AUDIO_SYS_CLOCK_HZ          24576000u
#define PDM_DATA                    P10_5
#define PDM_CLK                     P10_4

// Піни підключення драйвера P9813 (DIN та CIN)
#define P9813_DATA_PIN              P9_0
#define P9813_CLK_PIN               P9_1

#define IAS_LED_PWM_FREQUENCY       (1)
#define ADV_LED_PWM_FREQUENCY       (1)

#define MIC_GAIN                    20      // 0.5 dB steps, range -24..21
#define RECORD_SECONDS              2u

#define WINDOW_SAMPLES              (EI_CLASSIFIER_RAW_SAMPLE_COUNT)
#define RECORD_SAMPLES              24000u   // 1.5 s
#define FRAME_WORDS                 1024u
#define WARMUP_FRAMES               4u

#define IAS_ALERT_LEVEL_LOW         (0u)
#define IAS_ALERT_LEVEL_MID         (1u)
#define IAS_ALERT_LEVEL_HIGH        (2u)

enum
{
    LED_ON_DUTY_CYCLE = 0,
    LED_BLINKING_DUTY_CYCLE = 50,
    LED_OFF_DUTY_CYCLE = 100
};

typedef enum
{
    APP_BT_ADV_OFF_CONN_OFF,
    APP_BT_ADV_ON_CONN_OFF,
    APP_BT_ADV_OFF_CONN_ON
} app_bt_adv_conn_mode_t;

/*******************************************************************************
* Variables
********************************************************************************/
static cyhal_pdm_pcm_t pdm_pcm;
static cyhal_clock_t   audio_clock;
static cyhal_clock_t   pll_clock;

static cyhal_pwm_t     ias_led_pwm;
#ifdef CYBSP_USER_LED2
static cyhal_pwm_t     adv_led_pwm;
#endif

static volatile bool button_flag  = false;
static volatile bool pdm_pcm_flag = false;

static int16_t frame[FRAME_WORDS];
static int16_t recording[RECORD_SAMPLES];
static const int16_t *window_start = recording;

static cyhal_gpio_callback_data_t button_cb_data;

static SemaphoreHandle_t strip_mutex = nullptr;

static uint16_t               bt_connection_id = 0;
static app_bt_adv_conn_mode_t app_bt_adv_conn_state = APP_BT_ADV_OFF_CONN_OFF;

volatile int uxTopUsedPriority;

/*******************************************************************************
* Forward Declarations (C linkage for BTSTACK callbacks)
********************************************************************************/
extern "C" {
typedef void (*pfn_free_buffer_t)(uint8_t *);

static void                   le_app_init                        (void);
static void                   ias_led_update                     (void);
static void                   adv_led_update                     (void);
static void*                  app_alloc_buffer                   (int len);
static void                   app_free_buffer                    (uint8_t *p_event_data);
static gatt_db_lookup_table_t *le_app_find_by_handle             (uint16_t handle);

static wiced_bt_gatt_status_t le_app_write_handler              (uint16_t conn_id,
                                                                  wiced_bt_gatt_opcode_t opcode,
                                                                  wiced_bt_gatt_write_req_t *p_write_req,
                                                                  uint16_t len_req,
                                                                  uint16_t *p_error_handle);
static wiced_bt_gatt_status_t le_app_read_handler               (uint16_t conn_id,
                                                                  wiced_bt_gatt_opcode_t opcode,
                                                                  wiced_bt_gatt_read_t *p_read_req,
                                                                  uint16_t len_req,
                                                                  uint16_t *p_error_handle);
static wiced_bt_gatt_status_t le_app_connect_handler            (wiced_bt_gatt_connection_status_t *p_conn_status);
static wiced_bt_gatt_status_t le_app_server_handler             (wiced_bt_gatt_attribute_request_t *p_attr_req,
                                                                  uint16_t *p_error_handle);
static wiced_bt_gatt_status_t le_app_gatt_event_callback        (wiced_bt_gatt_evt_t event,
                                                                  wiced_bt_gatt_event_data_t *p_event_data);
static wiced_bt_dev_status_t  app_bt_management_callback         (wiced_bt_management_evt_t event,
                                                                  wiced_bt_management_evt_data_t *p_event_data);
static wiced_bt_gatt_status_t app_bt_gatt_req_read_by_type_handler(uint16_t conn_id,
                                                                     wiced_bt_gatt_opcode_t opcode,
                                                                     wiced_bt_gatt_read_by_type_t *p_read_req,
                                                                     uint16_t len_requested,
                                                                     uint16_t *p_error_handle);
}

/*******************************************************************************
* P9813 Driver & Thread-Safe RGB Control (DIN = P9.0, CIN = P9.1)
********************************************************************************/
static void p9813_send_byte(uint8_t data)
{
    for (int i = 0; i < 8; i++)
    {
        cyhal_gpio_write(P9813_DATA_PIN, (data & 0x80u) != 0u);
        cyhal_system_delay_us(5u);

        cyhal_gpio_write(P9813_CLK_PIN, true);
        cyhal_system_delay_us(5u);
        cyhal_gpio_write(P9813_CLK_PIN, false);
        cyhal_system_delay_us(5u);

        data <<= 1;
    }
}

static void p9813_set_color(uint8_t r, uint8_t g, uint8_t b)
{
    // Обмін зеленого та синього каналів
    uint8_t tmp = g;
    g = b;
    b = tmp;

    // Початковий кадр (32 біти нулів)
    for (int i = 0; i < 4; i++) { p9813_send_byte(0x00u); }

    // Контрольний байт (прапорець 11 + інвертовані старші біти B, G, R)
    uint8_t flag = 0xC0u;
    if ((b & 0x80u) == 0u) flag |= 0x20u;
    if ((b & 0x40u) == 0u) flag |= 0x10u;
    if ((g & 0x80u) == 0u) flag |= 0x08u;
    if ((g & 0x40u) == 0u) flag |= 0x04u;
    if ((r & 0x80u) == 0u) flag |= 0x02u;
    if ((r & 0x40u) == 0u) flag |= 0x01u;

    // Порядок байтів для чипа P9813: Flag, Blue, Green, Red
    p9813_send_byte(flag);
    p9813_send_byte(b);
    p9813_send_byte(g);
    p9813_send_byte(r);

    // Кінцевий кадр для фіксації кольору (32 біти нулів)
    for (int i = 0; i < 4; i++) { p9813_send_byte(0x00u); }
}

static void apply_rgb_color(uint8_t r, uint8_t g, uint8_t b)
{
    if (strip_mutex != nullptr)
    {
        xSemaphoreTake(strip_mutex, portMAX_DELAY);
    }

    p9813_set_color(r, g, b);

    if (strip_mutex != nullptr)
    {
        xSemaphoreGive(strip_mutex);
    }
}

/*******************************************************************************
* Audio & Edge Impulse Voice Recognition
********************************************************************************/
static void button_isr_handler(void *arg, cyhal_gpio_event_t event)
{
    (void)arg;
    (void)event;
    button_flag = true;
}

static void pdm_pcm_isr_handler(void *arg, cyhal_pdm_pcm_event_t event)
{
    (void)arg;
    (void)event;
    pdm_pcm_flag = true;
}

static void clock_init(void)
{
    cyhal_clock_reserve(&pll_clock, &CYHAL_CLOCK_PLL[0]);
    cyhal_clock_set_frequency(&pll_clock, AUDIO_SYS_CLOCK_HZ, NULL);
    cyhal_clock_set_enabled(&pll_clock, true, true);

    cyhal_clock_reserve(&audio_clock, &CYHAL_CLOCK_HF[1]);
    cyhal_clock_set_source(&audio_clock, &pll_clock);
    cyhal_clock_set_enabled(&audio_clock, true, true);
}

static void read_frame_blocking(void)
{
    pdm_pcm_flag = false;
    cyhal_pdm_pcm_read_async(&pdm_pcm, frame, FRAME_WORDS);
    while (!pdm_pcm_flag)
    {
        taskYIELD();
    }
}

static void record_audio(void)
{
    cyhal_pdm_pcm_clear(&pdm_pcm);

    uint64_t energy_l = 0, energy_r = 0;
    for (uint32_t f = 0; f < WARMUP_FRAMES; f++)
    {
        read_frame_blocking();
        for (uint32_t i = 0; i + 1 < FRAME_WORDS; i += 2)
        {
            energy_l += (uint64_t)abs(frame[i]);
            energy_r += (uint64_t)abs(frame[i + 1]);
        }
    }
    const uint32_t ch = (energy_r > energy_l) ? 1u : 0u;

    uint32_t n = 0;
    while (n < RECORD_SAMPLES)
    {
        read_frame_blocking();
        for (uint32_t i = ch; i < FRAME_WORDS && n < RECORD_SAMPLES; i += 2)
        {
            recording[n++] = frame[i];
        }
    }
}

static void select_loudest_window(void)
{
    const uint32_t step = SAMPLE_RATE_HZ / 100u;
    uint64_t best = 0;
    uint32_t best_start = 0;

    for (uint32_t start = 0; start + WINDOW_SAMPLES <= RECORD_SAMPLES; start += step)
    {
        uint64_t e = 0;
        for (uint32_t i = start; i < start + WINDOW_SAMPLES; i += 4)
        {
            e += (uint64_t)abs(recording[i]);
        }
        if (e > best)
        {
            best = e;
            best_start = start;
        }
    }
    window_start = &recording[best_start];
}

static int get_audio_data(size_t offset, size_t length, float *out_ptr)
{
    numpy::int16_to_float(&window_start[offset], out_ptr, length);
    return 0;
}

static void print_percent(float v)
{
    int p = (int)(v * 1000.0f + 0.5f);
    printf("%3d.%d%%", p / 10, p % 10);
}

static void voice_recognition_init(void)
{
    cyhal_gpio_init(CYBSP_USER_LED, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG, CYBSP_LED_STATE_OFF);
    cyhal_gpio_init(CYBSP_USER_BTN, CYHAL_GPIO_DIR_INPUT, CYHAL_GPIO_DRIVE_PULLUP, CYBSP_BTN_OFF);
    button_cb_data.callback     = button_isr_handler;
    button_cb_data.callback_arg = NULL;
    cyhal_gpio_register_callback(CYBSP_USER_BTN, &button_cb_data);
    cyhal_gpio_enable_event(CYBSP_USER_BTN, CYHAL_GPIO_IRQ_FALL, CYHAL_ISR_PRIORITY_DEFAULT, true);

    cyhal_pdm_pcm_cfg_t pdm_cfg;
    memset(&pdm_cfg, 0, sizeof(pdm_cfg));
    pdm_cfg.sample_rate     = SAMPLE_RATE_HZ;
    pdm_cfg.decimation_rate = DECIMATION_RATE;
    pdm_cfg.mode            = CYHAL_PDM_PCM_MODE_STEREO;
    pdm_cfg.word_length     = 16;
    pdm_cfg.left_gain       = MIC_GAIN;
    pdm_cfg.right_gain      = MIC_GAIN;

    cy_rslt_t result = cyhal_pdm_pcm_init(&pdm_pcm, PDM_DATA, PDM_CLK, &audio_clock, &pdm_cfg);
    if (result != CY_RSLT_SUCCESS)
    {
        printf("ERROR: PDM init failed (0x%08lx)\r\n", (unsigned long)result);
        CY_ASSERT(0);
    }
    cyhal_pdm_pcm_register_callback(&pdm_pcm, pdm_pcm_isr_handler, NULL);
    cyhal_pdm_pcm_enable_event(&pdm_pcm, CYHAL_PDM_PCM_ASYNC_COMPLETE, CYHAL_ISR_PRIORITY_DEFAULT, true);
    cyhal_pdm_pcm_start(&pdm_pcm);
}

// Largest block that malloc can still give (for memory check)
static size_t largest_free_block(void)
{
    size_t lo = 0, hi = 300 * 1024;
    while (lo < hi)
    {
        size_t mid = (lo + hi + 1) / 2;
        void *p = malloc(mid);
        if (p) { free(p); lo = mid; } else { hi = mid - 1; }
    }
    return lo;
}

static void voice_task(void *pvParameters)
{
    (void)pvParameters;
    printf("\r\n\r\nPress SW2, then say a color.\r\n");

    for (;;)
    {
        if (!button_flag)
        {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        button_flag = false;

        printf("\r\n>>> Listening... (2 s)\r\n");
        cyhal_gpio_write(CYBSP_USER_LED, CYBSP_LED_STATE_ON);
        record_audio();
        cyhal_gpio_write(CYBSP_USER_LED, CYBSP_LED_STATE_OFF);

        select_loudest_window();

        signal_t signal;
        signal.total_length = WINDOW_SAMPLES;
        signal.get_data     = &get_audio_data;

        ei_impulse_result_t ei_result;
        memset(&ei_result, 0, sizeof(ei_result));

        printf("Free heap (largest block): %u bytes\r\n", (unsigned)largest_free_block());

        EI_IMPULSE_ERROR err = run_classifier(&signal, &ei_result, false);
        if (err != EI_IMPULSE_OK)
        {
            printf("ERROR: run_classifier failed (%d)\r\n", (int)err);
            continue;
        }

        size_t best_i = 0;
        for (size_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++)
        {
            printf("  %-8s ", ei_result.classification[i].label);
            print_percent(ei_result.classification[i].value);
            printf("\r\n");
            if (ei_result.classification[i].value > ei_result.classification[best_i].value)
            {
                best_i = i;
            }
        }

        const char *best_label = ei_result.classification[best_i].label;
        const bool is_color = (strcmp(best_label, "noise") != 0) && (strcmp(best_label, "unknown") != 0);

        if (is_color)
        {
            printf("==> Recognized: %s\r\n", best_label);

            if (strcmp(best_label, "Red") == 0)
            {
                apply_rgb_color(255, 0, 0);
            }
            else if (strcmp(best_label, "Green") == 0)
            {
                apply_rgb_color(0, 255, 0);
            }
            else if (strcmp(best_label, "Blue") == 0)
            {
                apply_rgb_color(0, 0, 255);
            }
            else if (strcmp(best_label, "off") == 0)
            {
                apply_rgb_color(0, 0, 0);
            }
        }
        else
        {
            printf("==> (%s)\r\n", best_label);
        }

        printf("\r\nPress SW2, then say a color.\r\n");
    }
}

/*******************************************************************************
* Bluetooth Stack & GATT Handlers
********************************************************************************/
static void app_free_buffer(uint8_t *p_buf)
{
    vPortFree(p_buf);
}

static void* app_alloc_buffer(int len)
{
    return pvPortMalloc(len);
}

static gatt_db_lookup_table_t *le_app_find_by_handle(uint16_t handle)
{
    for (int i = 0; i < app_gatt_db_ext_attr_tbl_size; i++)
    {
        if (handle == app_gatt_db_ext_attr_tbl[i].handle)
        {
            return (&app_gatt_db_ext_attr_tbl[i]);
        }
    }
    return NULL;
}

static void adv_led_update(void)
{
#ifdef CYBSP_USER_LED2
    cy_rslt_t cy_result = CY_RSLT_SUCCESS;
    cyhal_pwm_stop(&adv_led_pwm);

    switch (app_bt_adv_conn_state)
    {
        case APP_BT_ADV_OFF_CONN_OFF:
            cy_result = cyhal_pwm_set_duty_cycle(&adv_led_pwm, LED_OFF_DUTY_CYCLE, ADV_LED_PWM_FREQUENCY);
            break;
        case APP_BT_ADV_ON_CONN_OFF:
            cy_result = cyhal_pwm_set_duty_cycle(&adv_led_pwm, LED_BLINKING_DUTY_CYCLE, ADV_LED_PWM_FREQUENCY);
            break;
        case APP_BT_ADV_OFF_CONN_ON:
            cy_result = cyhal_pwm_set_duty_cycle(&adv_led_pwm, LED_ON_DUTY_CYCLE, ADV_LED_PWM_FREQUENCY);
            break;
        default:
            cy_result = cyhal_pwm_set_duty_cycle(&adv_led_pwm, LED_OFF_DUTY_CYCLE, ADV_LED_PWM_FREQUENCY);
            break;
    }

    if (CY_RSLT_SUCCESS != cy_result)
    {
        printf("Failed to set duty cycle parameters!!");
    }

    cy_result = cyhal_pwm_start(&adv_led_pwm);
    if (CY_RSLT_SUCCESS != cy_result)
    {
        printf("Failed to start PWM !!");
    }
#endif
}

static void ias_led_update(void)
{
    cy_rslt_t cy_result = CY_RSLT_SUCCESS;
    cyhal_pwm_stop(&ias_led_pwm);

    if (APP_BT_ADV_OFF_CONN_ON == app_bt_adv_conn_state)
    {
        switch (app_ias_alert_level[0])
        {
            case IAS_ALERT_LEVEL_LOW:
                cy_result = cyhal_pwm_set_duty_cycle(&ias_led_pwm, LED_OFF_DUTY_CYCLE, IAS_LED_PWM_FREQUENCY);
                break;
            case IAS_ALERT_LEVEL_MID:
                cy_result = cyhal_pwm_set_duty_cycle(&ias_led_pwm, LED_BLINKING_DUTY_CYCLE, IAS_LED_PWM_FREQUENCY);
                break;
            case IAS_ALERT_LEVEL_HIGH:
            default:
                cy_result = cyhal_pwm_set_duty_cycle(&ias_led_pwm, LED_ON_DUTY_CYCLE, IAS_LED_PWM_FREQUENCY);
                break;
        }
    }
    else
    {
        cy_result = cyhal_pwm_set_duty_cycle(&ias_led_pwm, LED_OFF_DUTY_CYCLE, IAS_LED_PWM_FREQUENCY);
    }

    if (CY_RSLT_SUCCESS != cy_result)
    {
        printf("Failed to set duty cycle parameters!!");
    }

    cy_result = cyhal_pwm_start(&ias_led_pwm);
    if (CY_RSLT_SUCCESS != cy_result)
    {
        printf("Failed to start PWM !!");
    }
}

static wiced_bt_gatt_status_t le_app_set_value(uint16_t attr_handle,
                                                uint8_t *p_val,
                                                uint16_t len)
{
    wiced_bool_t isHandleInTable = WICED_FALSE;
    wiced_bool_t validLen = WICED_FALSE;
    wiced_bt_gatt_status_t gatt_status = WICED_BT_GATT_INVALID_HANDLE;

    for (int i = 0; i < app_gatt_db_ext_attr_tbl_size; i++)
    {
        if (app_gatt_db_ext_attr_tbl[i].handle == attr_handle)
        {
            isHandleInTable = WICED_TRUE;
            validLen = (app_gatt_db_ext_attr_tbl[i].max_len >= len);

            if (validLen)
            {
                app_gatt_db_ext_attr_tbl[i].cur_len = len;
                memcpy(app_gatt_db_ext_attr_tbl[i].p_data, p_val, len);
                gatt_status = WICED_BT_GATT_SUCCESS;

                switch (attr_handle)
                {
                    case HDLC_IAS_ALERT_LEVEL_VALUE:
                        printf("Alert Level = %d\n", app_ias_alert_level[0]);
                        ias_led_update();
                        break;

                    case HDLD_GATT_SERVICE_CHANGED_CLIENT_CHAR_CONFIG:
                        gatt_status = WICED_BT_GATT_SUCCESS;
                        break;

                    default:
                        if (len >= 3U)
                        {
                            printf("RGB set: R=%u, G=%u, B=%u\n", p_val[0], p_val[1], p_val[2]);
                            apply_rgb_color(p_val[0], p_val[1], p_val[2]);
                        }
                        break;
                }
            }
            else
            {
                gatt_status = WICED_BT_GATT_INVALID_ATTR_LEN;
            }
            break;
        }
    }

    if (!isHandleInTable)
    {
        printf("Write Request to Invalid Handle: 0x%x\n", attr_handle);
        gatt_status = WICED_BT_GATT_WRITE_NOT_PERMIT;
    }

    return gatt_status;
}

static wiced_bt_gatt_status_t le_app_write_handler(uint16_t conn_id,
                                                    wiced_bt_gatt_opcode_t opcode,
                                                    wiced_bt_gatt_write_req_t *p_write_req,
                                                    uint16_t len_req,
                                                    uint16_t *p_error_handle)
{
    (void)len_req;
    wiced_bt_gatt_status_t gatt_status = WICED_BT_GATT_INVALID_HANDLE;

    *p_error_handle = p_write_req->handle;

    gatt_status = le_app_set_value(p_write_req->handle,
                                   p_write_req->p_val,
                                   p_write_req->val_len);

    if (WICED_BT_GATT_SUCCESS != gatt_status)
    {
        printf("WARNING: GATT set attr status 0x%x\n", gatt_status);
    }
    else if (GATT_REQ_WRITE == opcode)
    {
        wiced_bt_gatt_server_send_write_rsp(conn_id, opcode, p_write_req->handle);
    }

    return gatt_status;
}

static wiced_bt_gatt_status_t le_app_read_handler(uint16_t conn_id,
                                                   wiced_bt_gatt_opcode_t opcode,
                                                   wiced_bt_gatt_read_t *p_read_req,
                                                   uint16_t len_req,
                                                   uint16_t *p_error_handle)
{
    gatt_db_lookup_table_t *puAttribute;
    int attr_len_to_copy;
    uint8_t *from;
    int to_send;

    *p_error_handle = p_read_req->handle;

    puAttribute = le_app_find_by_handle(p_read_req->handle);
    if (NULL == puAttribute)
    {
        return WICED_BT_GATT_INVALID_HANDLE;
    }

    attr_len_to_copy = puAttribute->cur_len;
    if (p_read_req->offset >= puAttribute->cur_len)
    {
        return WICED_BT_GATT_INVALID_OFFSET;
    }

    to_send = MIN(len_req, attr_len_to_copy - p_read_req->offset);
    from = ((uint8_t *)puAttribute->p_data) + p_read_req->offset;

    return wiced_bt_gatt_server_send_read_handle_rsp(conn_id, opcode, to_send, from, NULL);
}

static wiced_bt_gatt_status_t le_app_connect_handler(wiced_bt_gatt_connection_status_t *p_conn_status)
{
    wiced_bt_gatt_status_t gatt_status = WICED_BT_GATT_SUCCESS;

    if (NULL != p_conn_status)
    {
        if (p_conn_status->connected)
        {
            printf("Connected : BDA ");
            print_bd_address(p_conn_status->bd_addr);
            printf("Connection ID '%d' \n", p_conn_status->conn_id);

            bt_connection_id = p_conn_status->conn_id;
            app_bt_adv_conn_state = APP_BT_ADV_OFF_CONN_ON;
        }
        else
        {
            printf("Disconnected : BDA ");
            print_bd_address(p_conn_status->bd_addr);
            printf("Connection ID '%d', Reason '%s'\n", p_conn_status->conn_id, get_bt_gatt_disconn_reason_name(p_conn_status->reason));

            bt_connection_id = 0;
            wiced_bt_start_advertisements(BTM_BLE_ADVERT_UNDIRECTED_HIGH, 0, NULL);
            app_bt_adv_conn_state = APP_BT_ADV_ON_CONN_OFF;
            ias_led_update();
        }

        adv_led_update();
        gatt_status = WICED_BT_GATT_ERROR;
    }

    return gatt_status;
}

static wiced_bt_gatt_status_t le_app_server_handler(wiced_bt_gatt_attribute_request_t *p_attr_req,
                                                     uint16_t *p_error_handle)
{
    wiced_bt_gatt_status_t gatt_status = WICED_BT_GATT_SUCCESS;

    switch (p_attr_req->opcode)
    {
        case GATT_REQ_READ:
        case GATT_REQ_READ_BLOB:
            gatt_status = le_app_read_handler(p_attr_req->conn_id, p_attr_req->opcode,
                                              &p_attr_req->data.read_req,
                                              p_attr_req->len_requested,
                                              p_error_handle);
            break;

        case GATT_REQ_WRITE:
        case GATT_CMD_WRITE:
            gatt_status = le_app_write_handler(p_attr_req->conn_id,
                                               p_attr_req->opcode,
                                               &p_attr_req->data.write_req,
                                               p_attr_req->len_requested,
                                               p_error_handle);
            break;

        case GATT_REQ_MTU:
            gatt_status = wiced_bt_gatt_server_send_mtu_rsp(p_attr_req->conn_id,
                                                              p_attr_req->data.remote_mtu,
                                                              CY_BT_MTU_SIZE);
            break;

        case GATT_HANDLE_VALUE_NOTIF:
            printf("Notfication send complete\n");
            break;

        case GATT_REQ_READ_BY_TYPE:
            gatt_status = app_bt_gatt_req_read_by_type_handler(p_attr_req->conn_id,
                                                               p_attr_req->opcode,
                                                               &p_attr_req->data.read_by_type,
                                                               p_attr_req->len_requested,
                                                               p_error_handle);
            break;

        default:
            printf("ERROR: Unhandled GATT Connection Request case: %d\n", p_attr_req->opcode);
            gatt_status = WICED_BT_GATT_ERROR;
            break;
    }

    return gatt_status;
}

static wiced_bt_gatt_status_t le_app_gatt_event_callback(wiced_bt_gatt_evt_t event,
                                                         wiced_bt_gatt_event_data_t *p_event_data)
{
    wiced_bt_gatt_status_t gatt_status = WICED_BT_GATT_SUCCESS;
    wiced_bt_gatt_attribute_request_t *p_attr_req = &p_event_data->attribute_request;
    uint16_t error_handle = 0;

    switch (event)
    {
        case GATT_CONNECTION_STATUS_EVT:
            gatt_status = le_app_connect_handler(&p_event_data->connection_status);
            break;

        case GATT_ATTRIBUTE_REQUEST_EVT:
            gatt_status = le_app_server_handler(p_attr_req, &error_handle);
            if (gatt_status != WICED_BT_GATT_SUCCESS)
            {
                wiced_bt_gatt_server_send_error_rsp(p_attr_req->conn_id,
                                                    p_attr_req->opcode,
                                                    error_handle,
                                                    gatt_status);
            }
            break;

        case GATT_GET_RESPONSE_BUFFER_EVT:
            p_event_data->buffer_request.buffer.p_app_rsp_buffer =
  			  (uint8_t *)app_alloc_buffer(p_event_data->buffer_request.len_requested);
            p_event_data->buffer_request.buffer.p_app_ctxt = (void *)app_free_buffer;
            gatt_status = WICED_BT_GATT_SUCCESS;
            break;

        case GATT_APP_BUFFER_TRANSMITTED_EVT:
        {
            pfn_free_buffer_t pfn_free = (pfn_free_buffer_t)p_event_data->buffer_xmitted.p_app_ctxt;
            if (pfn_free)
            {
                pfn_free(p_event_data->buffer_xmitted.p_app_data);
            }
            gatt_status = WICED_BT_GATT_SUCCESS;
        }
            break;

        default:
            gatt_status = WICED_BT_GATT_ERROR;
            break;
    }

    return gatt_status;
}

static wiced_bt_gatt_status_t app_bt_gatt_req_read_by_type_handler(uint16_t conn_id,
                                                                   wiced_bt_gatt_opcode_t opcode,
                                                                   wiced_bt_gatt_read_by_type_t *p_read_req,
                                                                   uint16_t len_requested,
                                                                   uint16_t *p_error_handle)
{
    gatt_db_lookup_table_t *puAttribute;
    uint16_t last_handle = 0;
    uint16_t attr_handle = p_read_req->s_handle;
    uint8_t *p_rsp = (uint8_t *)app_alloc_buffer(len_requested);
    uint8_t pair_len = 0;
    int used_len = 0;

    if (NULL == p_rsp)
    {
        printf("No memory, len_requested: %d!!\r\n", len_requested);
        return WICED_BT_GATT_INSUF_RESOURCE;
    }

    while (WICED_TRUE)
    {
        *p_error_handle = attr_handle;
        last_handle = attr_handle;
        attr_handle = wiced_bt_gatt_find_handle_by_type(attr_handle, p_read_req->e_handle,
                                                        &p_read_req->uuid);
        if (0 == attr_handle)
        {
            break;
        }

        if (NULL == (puAttribute = le_app_find_by_handle(attr_handle)))
        {
            printf("found type but no attribute for %d \r\n", last_handle);
            app_free_buffer(p_rsp);
            return WICED_BT_GATT_INVALID_HANDLE;
        }

        {
            int filled = wiced_bt_gatt_put_read_by_type_rsp_in_stream(p_rsp + used_len, len_requested - used_len, &pair_len,
                                                                    attr_handle, puAttribute->cur_len, puAttribute->p_data);
            if (0 == filled)
            {
                break;
            }
            used_len += filled;
        }

        attr_handle++;
    }

    if (0 == used_len)
    {
        printf("attr not found  start_handle: 0x%04x  end_handle: 0x%04x  Type: 0x%04x\r\n",
               p_read_req->s_handle, p_read_req->e_handle, p_read_req->uuid.uu.uuid16);
        app_free_buffer(p_rsp);
        return WICED_BT_GATT_INVALID_HANDLE;
    }

    return wiced_bt_gatt_server_send_read_by_type_rsp(conn_id, opcode, pair_len, used_len, p_rsp, (void *)app_free_buffer);
}

static void le_app_init(void)
{
    cy_rslt_t cy_result = CY_RSLT_SUCCESS;
    wiced_result_t wiced_result = WICED_BT_SUCCESS;
    wiced_bt_gatt_status_t gatt_status = WICED_BT_GATT_SUCCESS;

    cy_result = cyhal_pwm_init_adv(&ias_led_pwm, CYBSP_USER_LED1, NC, CYHAL_PWM_RIGHT_ALIGN, true, 0u, false, NULL);
    if (CY_RSLT_SUCCESS != cy_result)
    {
        printf("IAS LED PWM Initialization has failed! \n");
        CY_ASSERT(0);
    }

#ifdef CYBSP_USER_LED2
    cy_result = cyhal_pwm_init_adv(&adv_led_pwm, CYBSP_USER_LED2, NC, CYHAL_PWM_RIGHT_ALIGN, true, 0u, false, NULL);
    if (CY_RSLT_SUCCESS != cy_result)
    {
        printf("Advertisement LED PWM Initialization has failed! \n");
        CY_ASSERT(0);
    }
#endif

    wiced_bt_set_pairable_mode(FALSE, FALSE);
    wiced_bt_ble_set_raw_advertisement_data(CY_BT_ADV_PACKET_DATA_SIZE, cy_bt_adv_packet_data);

    gatt_status = wiced_bt_gatt_register(le_app_gatt_event_callback);
    printf("GATT event Handler registration status: %s \n", get_bt_gatt_status_name(gatt_status));

    gatt_status = wiced_bt_gatt_db_init(gatt_database, gatt_database_len, NULL);
    printf("GATT database initialization status: %s \n", get_bt_gatt_status_name(gatt_status));

    wiced_result = wiced_bt_start_advertisements(BTM_BLE_ADVERT_UNDIRECTED_HIGH, 0, NULL);
    if (WICED_BT_SUCCESS != wiced_result)
    {
        printf("failed to start advertisement! \n");
        CY_ASSERT(0);
    }
}

static wiced_bt_dev_status_t app_bt_management_callback(wiced_bt_management_evt_t event,
                                                          wiced_bt_management_evt_data_t *p_event_data)
{
    wiced_bt_dev_status_t wiced_result = WICED_BT_SUCCESS;
    wiced_bt_device_address_t bda = { 0 };
    wiced_bt_ble_advert_mode_t *p_adv_mode = NULL;

    switch (event)
    {
        case BTM_ENABLED_EVT:
            if (WICED_BT_SUCCESS == p_event_data->enabled.status)
            {
                wiced_bt_set_local_bdaddr((uint8_t *)cy_bt_device_address, BLE_ADDR_PUBLIC);
                wiced_bt_dev_read_local_addr(bda);
                printf("Local Bluetooth Address: ");
                print_bd_address(bda);

                le_app_init();
            }
            else
            {
                printf("Bluetooth Disabled \n");
            }
            break;

        case BTM_BLE_ADVERT_STATE_CHANGED_EVT:
            p_adv_mode = &p_event_data->ble_advert_state_changed;
            printf("Advertisement State Change: %s\n", get_bt_advert_mode_name(*p_adv_mode));

            if (BTM_BLE_ADVERT_OFF == *p_adv_mode)
            {
                printf("Advertisement stopped\n");
                app_bt_adv_conn_state = (0 == bt_connection_id) ? APP_BT_ADV_OFF_CONN_OFF : APP_BT_ADV_OFF_CONN_ON;
            }
            else
            {
                printf("Advertisement started\n");
                app_bt_adv_conn_state = APP_BT_ADV_ON_CONN_OFF;
            }

            adv_led_update();
            break;

        case BTM_BLE_CONNECTION_PARAM_UPDATE:
            printf("Connection parameter update status:%d, Connection Interval: %d, Connection Latency: %d, Connection Timeout: %d\n",
                   p_event_data->ble_connection_param_update.status,
                   p_event_data->ble_connection_param_update.conn_interval,
                   p_event_data->ble_connection_param_update.conn_latency,
                   p_event_data->ble_connection_param_update.supervision_timeout);
            break;

        default:
            printf("Unhandled Bluetooth Management Event: 0x%x %s\n", event, get_btm_event_name(event));
            break;
    }

    return wiced_result;
}

/*******************************************************************************
* Main Entry
********************************************************************************/
int main(void)
{
    uxTopUsedPriority = configMAX_PRIORITIES - 1;

    cy_rslt_t cy_result = cybsp_init();
    if (CY_RSLT_SUCCESS != cy_result)
    {
        CY_ASSERT(0);
    }

    __enable_irq();

    clock_init();

    cy_retarget_io_init(CYBSP_DEBUG_UART_TX, CYBSP_DEBUG_UART_RX, CY_RETARGET_IO_BAUDRATE);
    printf("\r\n************* Voice + BLE RGB Strip Start ************************\r\n");

    strip_mutex = xSemaphoreCreateMutex();
    if (strip_mutex == nullptr)
    {
        printf("ERROR: strip_mutex create failed!\r\n");
        CY_ASSERT(0);
    }

    cyhal_gpio_init(P9813_DATA_PIN, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG, false);
    cyhal_gpio_init(P9813_CLK_PIN, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG, false);
    apply_rgb_color(0, 0, 0);

    voice_recognition_init();

    cybt_platform_config_init(&cybsp_bt_platform_cfg);
    wiced_result_t wiced_result = wiced_bt_stack_init(app_bt_management_callback, &wiced_bt_cfg_settings);
    if (WICED_BT_SUCCESS == wiced_result)
    {
        printf("Bluetooth Stack Initialization Successful\r\n");
    }
    else
    {
        printf("Bluetooth Stack Initialization failed!!\r\n");
        CY_ASSERT(0);
    }

    // Окреме завдання для голосового керування поруч із задачами BTSTACK
    BaseType_t task_ok = xTaskCreate(voice_task,
                                     "VoiceTask",
                                     configMINIMAL_STACK_SIZE + 2048,
                                     nullptr,
                                     tskIDLE_PRIORITY + 2,
                                     nullptr);
    if (task_ok != pdPASS)
    {
        printf("ERROR: VoiceTask create failed!\r\n");
        CY_ASSERT(0);
    }

    vTaskStartScheduler();

    CY_ASSERT(0);
}

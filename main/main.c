#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_attr.h"
#include "esp_timer.h"
#include "esp_err.h"

/* ---------- Config ---------- */
#define PIN_LED1      GPIO_NUM_2    // Beacon LED1 (gate warning light)
#define PIN_SW1       GPIO_NUM_10   // Switch 1: truck entering (pad D10), to GND
#define PIN_SW2       GPIO_NUM_21   // Switch 2: truck leaving (pad D6), to GND
#define PIN_SDA       8
#define PIN_SCL       9
#define OLED_ADDR     0x3C
#define OLED_W        128
#define OLED_H        32
#define COLS          21            // 21 characters of 6 px = 126 px
#define LINES         4             // 4 lines of 8 px = 32 px

#define CYCLE_MS      5000          // a granted request keeps the gate busy for 5 s
#define RAPID_MS      100           // Switch 1: LED toggles every 100 ms
#define SLOW_MS       1000          // Switch 2: LED toggles every 1 s
#define DEBOUNCE_MS   50            // switch debounce
#define NO_ACTION_MS  1500          // how long a refusal message stays on the OLED
#define PRIO_GATE     3

// Delay of at least 1 tick, so a short delay never becomes 0 ticks.
static inline void delay_ms(uint32_t ms) {
    TickType_t t = pdMS_TO_TICKS(ms);
    vTaskDelay(t ? t : 1);
}

/* ---------- 5x7 font, ASCII 32..126 (one byte per column, bit0 = top) ---------- */
static const uint8_t FONT5X7[95][5] = {
    {0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},{0x14,0x7F,0x14,0x7F,0x14},
    {0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},{0x36,0x49,0x56,0x20,0x50},{0x00,0x08,0x07,0x03,0x00},
    {0x00,0x1C,0x22,0x41,0x00},{0x00,0x41,0x22,0x1C,0x00},{0x2A,0x1C,0x7F,0x1C,0x2A},{0x08,0x08,0x3E,0x08,0x08},
    {0x00,0x80,0x70,0x30,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x00,0x60,0x60,0x00},{0x20,0x10,0x08,0x04,0x02},
    {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},{0x72,0x49,0x49,0x49,0x46},{0x21,0x41,0x49,0x4D,0x33},
    {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x31},{0x41,0x21,0x11,0x09,0x07},
    {0x36,0x49,0x49,0x49,0x36},{0x46,0x49,0x49,0x29,0x1E},{0x00,0x00,0x14,0x00,0x00},{0x00,0x40,0x34,0x00,0x00},
    {0x00,0x08,0x14,0x22,0x41},{0x14,0x14,0x14,0x14,0x14},{0x00,0x41,0x22,0x14,0x08},{0x02,0x01,0x59,0x09,0x06},
    {0x3E,0x41,0x5D,0x59,0x4E},{0x7C,0x12,0x11,0x12,0x7C},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x41,0x3E},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},{0x3E,0x41,0x41,0x51,0x73},
    {0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},
    {0x7F,0x40,0x40,0x40,0x40},{0x7F,0x02,0x1C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},{0x26,0x49,0x49,0x49,0x32},
    {0x03,0x01,0x7F,0x01,0x03},{0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},
    {0x63,0x14,0x08,0x14,0x63},{0x03,0x04,0x78,0x04,0x03},{0x61,0x59,0x49,0x4D,0x43},{0x00,0x7F,0x41,0x41,0x00},
    {0x02,0x04,0x08,0x10,0x20},{0x00,0x41,0x41,0x7F,0x00},{0x04,0x02,0x01,0x02,0x04},{0x40,0x40,0x40,0x40,0x40},
    {0x00,0x03,0x07,0x08,0x00},{0x20,0x54,0x54,0x78,0x40},{0x7F,0x28,0x44,0x44,0x38},{0x38,0x44,0x44,0x44,0x28},
    {0x38,0x44,0x44,0x28,0x7F},{0x38,0x54,0x54,0x54,0x18},{0x00,0x08,0x7E,0x09,0x02},{0x18,0xA4,0xA4,0x9C,0x78},
    {0x7F,0x08,0x04,0x04,0x78},{0x00,0x44,0x7D,0x40,0x00},{0x20,0x40,0x40,0x3D,0x00},{0x7F,0x10,0x28,0x44,0x00},
    {0x00,0x41,0x7F,0x40,0x00},{0x7C,0x04,0x78,0x04,0x78},{0x7C,0x08,0x04,0x04,0x78},{0x38,0x44,0x44,0x44,0x38},
    {0xFC,0x18,0x24,0x24,0x18},{0x18,0x24,0x24,0x18,0xFC},{0x7C,0x08,0x04,0x04,0x08},{0x48,0x54,0x54,0x54,0x24},
    {0x04,0x04,0x3F,0x44,0x24},{0x3C,0x40,0x40,0x20,0x7C},{0x1C,0x20,0x40,0x20,0x1C},{0x3C,0x40,0x30,0x40,0x3C},
    {0x44,0x28,0x10,0x28,0x44},{0x4C,0x90,0x90,0x90,0x7C},{0x44,0x64,0x54,0x4C,0x44},{0x00,0x08,0x36,0x41,0x00},
    {0x00,0x00,0x77,0x00,0x00},{0x00,0x41,0x36,0x08,0x00},{0x02,0x01,0x02,0x04,0x02},
};

/* ---------- OLED (SSD1306 128x32) ---------- */
static i2c_master_dev_handle_t oled;
static uint8_t fb[OLED_W * OLED_H / 8];
static uint8_t tx[1 + OLED_W * OLED_H / 8];
static SemaphoreHandle_t oled_mtx;      // mutex: only one task at a time may use the OLED

static void oled_init(i2c_master_bus_handle_t bus) {
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = OLED_ADDR,
        .scl_speed_hz    = 400000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev_cfg, &oled));

    static const uint8_t init_seq[] = {
        0x00,
        0xAE, 0xD5, 0x80, 0xA8, 0x1F, 0xD3, 0x00, 0x40,
        0x8D, 0x14, 0x20, 0x00, 0xA1, 0xC8, 0xDA, 0x02,
        0x81, 0x8F, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6,
        0x2E,
        0x21, 0x00, OLED_W - 1,            // column window, set once
        0x22, 0x00, (OLED_H / 8) - 1,      // page window, set once
        0xAF,
    };
    ESP_ERROR_CHECK(i2c_master_transmit(oled, init_seq, sizeof(init_seq), 100));
}

static void oled_flush(void) {
    tx[0] = 0x40;
    memcpy(&tx[1], fb, sizeof(fb));
    i2c_master_transmit(oled, tx, sizeof(tx), 100);
}

// Text line = one OLED page (8 px). Glyph columns map straight onto page bytes.
static void put_text_at(int line, int x, const char *text) {
    if (line < 0 || line >= LINES) return;
    for (const char *p = text; *p && x + 5 <= OLED_W; p++, x += 6) {
        char c = *p;
        if (c < 32 || c > 126) c = '?';
        memcpy(&fb[line * OLED_W + x], FONT5X7[c - 32], 5);
    }
}

// Word-wrap text over several lines, starting at `line`. Returns the next free line.
static int put_wrapped(int line, const char *text) {
    char buf[COLS + 1];
    int n = 0;
    const char *p = text;
    while (*p) {
        while (*p == ' ') p++;
        if (!*p) break;
        const char *e = p;
        while (*e && *e != ' ') e++;
        int wl = (int)(e - p);
        if (wl > COLS) wl = COLS;
        if (n > 0 && n + 1 + wl > COLS) {          // word does not fit: emit this line
            buf[n] = '\0';
            put_text_at(line, 0, buf);
            line++; n = 0;
        }
        if (n > 0) buf[n++] = ' ';
        memcpy(&buf[n], p, wl);
        n += wl;
        p = e;
    }
    if (n > 0) { buf[n] = '\0'; put_text_at(line, 0, buf); line++; }
    return line;
}

// Show a status text on the OLED. The OLED mutex protects the frame buffer and the I2C bus.
static void oled_status(const char *text) {
    xSemaphoreTake(oled_mtx, portMAX_DELAY);
    memset(fb, 0, sizeof(fb));
    put_text_at(0, (OLED_W - 16 * 6) / 2, "Dock Gate Beacon");
    put_wrapped(2, text);
    oled_flush();
    xSemaphoreGive(oled_mtx);
}

/* ---------- Gate: mutex + two binary semaphores ---------- */
enum { MODE_IDLE = 0, MODE_RAPID = 1, MODE_SLOW = 2 };
static const char *const MODE_TEXT[3] = {
    "No Action Is Performed", "LED Blinking: Rapid", "LED Blinking: Slow",
};
static volatile int g_mode = MODE_IDLE;     // what the gate is doing now

static SemaphoreHandle_t gate_mutex;        // ownership of the gate and the LED

typedef struct {
    const char       *name;                 // for the serial log
    int               sw;                   // 1 or 2
    int               mode;                 // MODE_RAPID or MODE_SLOW
    uint32_t          toggle_ms;            // LED toggle interval
    SemaphoreHandle_t sem;                  // binary semaphore, given by the switch ISR
} gate_task_t;

static gate_task_t gates[2] = {
    { .name = "Task 1", .sw = 1, .mode = MODE_RAPID, .toggle_ms = RAPID_MS },
    { .name = "Task 2", .sw = 2, .mode = MODE_SLOW,  .toggle_ms = SLOW_MS  },
};

static inline long long now_ms(void) { return esp_timer_get_time() / 1000; }
static inline bool sw_pressed(int sw) { return gpio_get_level(sw == 1 ? PIN_SW1 : PIN_SW2) == 0; }

// Switch ISR: short, only the FromISR API. Wakes the matching task.
static void IRAM_ATTR sw_isr(void *arg) {
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR((SemaphoreHandle_t)arg, &woken);
    portYIELD_FROM_ISR(woken);
}

// "No Action Is Performed" for a short time, then show what the gate is doing again.
static void show_no_action(void) {
    oled_status(MODE_TEXT[MODE_IDLE]);
    delay_ms(NO_ACTION_MS);
    oled_status(MODE_TEXT[g_mode]);
}

// The gate is ours (mutex held): blink the LED for 5 s.
static void run_cycle(gate_task_t *t) {
    g_mode = t->mode;
    oled_status(MODE_TEXT[t->mode]);

    int64_t end = esp_timer_get_time() + (int64_t)CYCLE_MS * 1000;
    bool on = false;
    while (1) {
        int64_t remaining_ms = (end - esp_timer_get_time()) / 1000;
        if (remaining_ms <= 0) break;
        on = !on;
        gpio_set_level(PIN_LED1, on);
        uint32_t d = t->toggle_ms;
        if ((int64_t)d > remaining_ms) d = (uint32_t)remaining_ms;
        delay_ms(d);
    }
    gpio_set_level(PIN_LED1, 0);

    g_mode = MODE_IDLE;
    oled_status(MODE_TEXT[MODE_IDLE]);
}

// Task 1 (Switch 1) and Task 2 (Switch 2) share this code.
static void gate_task(void *pv) {
    gate_task_t *t = (gate_task_t *)pv;
    while (1) {
        xSemaphoreTake(t->sem, portMAX_DELAY);                // Blocked until the switch ISR gives it
        printf("[%6lld ms] %s: woken by Switch %d interrupt\n", now_ms(), t->name, t->sw);

        delay_ms(DEBOUNCE_MS);                                // debounce, then read both switches
        bool own  = sw_pressed(t->sw);
        bool both = sw_pressed(1) && sw_pressed(2);

        if (both) {                                           // both pressed together: neither granted
            printf("[%6lld ms] %s: both switches pressed -> No Action Is Performed\n", now_ms(), t->name);
            show_no_action();
        } else if (!own) {                                    // glitch, or the other task's switch
            printf("[%6lld ms] %s: own switch not pressed after debounce, ignored\n", now_ms(), t->name);
        } else if (xSemaphoreTake(gate_mutex, 0) != pdTRUE) { // try the gate, no waiting
            printf("[%6lld ms] %s: gate busy, request refused -> No Action Is Performed\n", now_ms(), t->name);
            show_no_action();
        } else {                                              // gate granted
            printf("[%6lld ms] %s: gate granted (mutex taken) -> %s for 5 s\n",
                   now_ms(), t->name, MODE_TEXT[t->mode]);
            run_cycle(t);
            xSemaphoreGive(gate_mutex);                       // release the gate
            printf("[%6lld ms] %s: gate released (mutex given)\n", now_ms(), t->name);
        }

        while (sw_pressed(t->sw)) delay_ms(10);               // wait until the switch is released
        delay_ms(DEBOUNCE_MS);
        while (xSemaphoreTake(t->sem, 0) == pdTRUE) { }       // drop bounce and queued presses
    }
}

void app_main(void) {
    // LED1: output, off
    gpio_config_t led = {
        .pin_bit_mask = 1ULL << PIN_LED1,
        .mode         = GPIO_MODE_OUTPUT,
    };
    gpio_config(&led);
    gpio_set_level(PIN_LED1, 0);

    // I2C + OLED
    i2c_master_bus_config_t bc = {
        .clk_source        = I2C_CLK_SRC_DEFAULT,
        .i2c_port          = I2C_NUM_0,
        .sda_io_num        = PIN_SDA,
        .scl_io_num        = PIN_SCL,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bc, &bus));
    oled_init(bus);

    // RTOS objects: two mutexes, two binary semaphores
    oled_mtx   = xSemaphoreCreateMutex();
    gate_mutex = xSemaphoreCreateMutex();
    gates[0].sem = xSemaphoreCreateBinary();
    gates[1].sem = xSemaphoreCreateBinary();
    oled_status(MODE_TEXT[MODE_IDLE]);
    printf("Gate beacon ready, tick rate %d Hz\n", (int)configTICK_RATE_HZ);

    xTaskCreate(gate_task, "Task 1", 4096, &gates[0], PRIO_GATE, NULL);
    xTaskCreate(gate_task, "Task 2", 4096, &gates[1], PRIO_GATE, NULL);

    // Switches: inputs with pull-up, interrupt on the falling edge (press)
    gpio_config_t sws = {
        .pin_bit_mask = (1ULL << PIN_SW1) | (1ULL << PIN_SW2),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .intr_type    = GPIO_INTR_NEGEDGE,
    };
    gpio_config(&sws);
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_SW1, sw_isr, gates[0].sem));
    ESP_ERROR_CHECK(gpio_isr_handler_add(PIN_SW2, sw_isr, gates[1].sem));
}
#include "ds1820b.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"

#define TAG "DS18B20"

static gpio_num_t s_pin = GPIO_NUM_NC;
static portMUX_TYPE s_ow_mux = portMUX_INITIALIZER_UNLOCKED;

// 1-Wire low-level
static inline void ow_release(void){ gpio_set_level(s_pin, 1); }
static inline void ow_drive0(void){ gpio_set_level(s_pin, 0); }
static inline void ow_delay_us(uint32_t us){ ets_delay_us(us); }

static bool ow_reset(void){
    portENTER_CRITICAL(&s_ow_mux);
    ow_drive0(); ow_delay_us(480);
    ow_release(); ow_delay_us(70);
    int present = !gpio_get_level(s_pin);
    portEXIT_CRITICAL(&s_ow_mux);
    ow_delay_us(410);
    return present;
}
static void ow_write_bit(int bit){
    portENTER_CRITICAL(&s_ow_mux);
    ow_drive0();
    if(bit){ ow_delay_us(6); ow_release(); ow_delay_us(64); }
    else   { ow_delay_us(60); ow_release(); ow_delay_us(10); }
    portEXIT_CRITICAL(&s_ow_mux);
}
static int ow_read_bit(void){
    int b;
    portENTER_CRITICAL(&s_ow_mux);
    ow_drive0(); ow_delay_us(3);
    ow_release(); ow_delay_us(10);
    b = gpio_get_level(s_pin);
    portEXIT_CRITICAL(&s_ow_mux);
    ow_delay_us(53);
    return b;
}
static void ow_write_byte(uint8_t v){ for(int i=0;i<8;i++) ow_write_bit((v>>i)&1); }
static uint8_t ow_read_byte(void){ uint8_t v=0; for(int i=0;i<8;i++) v|=(ow_read_bit()<<i); return v; }

bool ds18b20_init(gpio_num_t pin){
    s_pin = pin;
    gpio_config_t io = {
        .pin_bit_mask = (1ULL<<s_pin),
        .mode = GPIO_MODE_INPUT_OUTPUT_OD, // we read & drive
        .pull_up_en = GPIO_PULLUP_DISABLE, // prefer external 4.7k
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io);
    ow_release();

    if(!ow_reset()){
        ESP_LOGE(TAG,"No presence on GPIO %d", s_pin);
        return false;
    }

    // Configure 12-bit resolution (config=0x7F)
    ow_write_byte(0xCC); // SKIP ROM
    ow_write_byte(0x4E); // WRITE SCRATCHPAD
    ow_write_byte(0x4B); // TH (unused)
    ow_write_byte(0x46); // TL (unused)
    ow_write_byte(0x7F); // 12-bit

    return true;
}

bool ds18b20_read_centi(int32_t *out_centi){
    if(!out_centi || s_pin==GPIO_NUM_NC) return false;

    if(!ow_reset()) return false;
    ow_write_byte(0xCC); // SKIP ROM
    ow_write_byte(0x44); // CONVERT T

    // 12-bit conversion max ~750ms; give it margin
    vTaskDelay(pdMS_TO_TICKS(760));

    if(!ow_reset()) return false;
    ow_write_byte(0xCC);
    ow_write_byte(0xBE); // READ SCRATCHPAD

    uint8_t lsb = ow_read_byte();
    uint8_t msb = ow_read_byte();
    // (Skipping the remaining 7 bytes + CRC for brevity.)

    int16_t raw = (int16_t)((msb<<8)|lsb);   // signed
    // 0.0625°C per LSB → centi-°C: raw * 6.25 = raw * 625 / 100
    int32_t centi = (int32_t)raw * 625 / 100;

    *out_centi = centi;
    return true;
}
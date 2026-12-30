#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"

#define I2C_SDA_PIN     GPIO_NUM_20
#define I2C_SCL_PIN     GPIO_NUM_21
#define I2C_FREQ_HZ     100000
#define BME280_ADDR     0x76
#define BME280_REG_ID  0xD0
#define BME280_EXPECTED_ID 0x60
#define BME280_REG_CALIB_T   0x88   // 6 Bytes: 0x88..0x8D (dig_T1..dig_T3)
#define BME280_REG_CTRL_MEAS 0xF4   // Steuerregister für Oversampling & Modus
#define BME280_REG_TEMP_MSB  0xFA   // 3 Bytes: 0xFA..0xFC (Temperatur-Rohdaten)

#define BME280_CTRL_MEAS_NORM 0x27
#define OLED_ADDR 0x3C


static const char *TAG = "i2c_bme280";

typedef struct {
    uint16_t dig_T1;
    int16_t  dig_T2;
    int16_t  dig_T3;
} bme280_calib_t;

// I2C Bus auf den Pins anlegen (SDA = GPIO 20, SCL = GPIO 21)

static esp_err_t i2c_master_init(i2c_master_bus_handle_t *bus_handle)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = I2C_SDA_PIN,
        .scl_io_num = I2C_SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    return i2c_new_master_bus(&bus_cfg, bus_handle);
}

// meldet BME 280 als Gerät auf bestehendem Bus an
static esp_err_t bme280_add_device(i2c_master_bus_handle_t bus_handle,
                                   i2c_master_dev_handle_t *dev_handle)
{
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = BME280_ADDR,
        .scl_speed_hz = I2C_FREQ_HZ,
    };
    return i2c_master_bus_add_device(bus_handle, &dev_cfg, dev_handle);
}

// meldet OLED als Gerät auf Bus an 

static esp_err_t oled_add_device(i2c_master_bus_handle_t bus_handle,
                                 i2c_master_dev_handle_t *dev_handle)
{
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = OLED_ADDR,
        .scl_speed_hz = I2C_FREQ_HZ,
    };
    return i2c_master_bus_add_device(bus_handle, &dev_cfg, dev_handle);
}
// Hilfsfunktion: Registeradresse schicken, dann 'len' Bytes einlesen

static esp_err_t bme280_read_reg(i2c_master_dev_handle_t dev_handle,  uint8_t reg_addr, uint8_t *data, size_t len)

{
    
    return i2c_master_transmit_receive(
        dev_handle,        // Welches I2C-Gerät wird angesprochen?
        &reg_addr,         // Puffer mit den zu sendenden Bytes (hier: 1 Byte = Registeradresse)
        1,                 // Anzahl der zu sendenden Bytes
        data,              // Zielpuffer für die gelesenen Daten
        len,               // Wie viele Bytes sollen gelesen werden?
        pdMS_TO_TICKS(100) // Timeout: maximal 100 ms warten, falls etwas hängt
    );
}

// Schreibfunktion mit Parametern dev_handle: welches I2C Gerät, reg_addr: in welches Register wird geschrieben, value: was kommt rein
static esp_err_t bme280_write_reg(i2c_master_dev_handle_t dev_handle, uint8_t reg_addr, uint8_t value){
    uint8_t buf[2] = {reg_addr, value};
    return i2c_master_transmit(dev_handle, buf, sizeof(buf), pdMS_TO_TICKS(100));
}

// Auslesen der Kalibrierwerte aus dem BME 280
static esp_err_t bme280_read_temp_calib(i2c_master_dev_handle_t dev_handle, bme280_calib_t *calib)
{
    uint8_t buf[6] = {0};
    // lies die 6 Kallibrierungsbytes ab Adresse 0x88
    esp_err_t ret = bme280_read_reg(dev_handle, BME280_REG_CALIB_T, buf, sizeof(buf));
    if(ret != ESP_OK){
        return ret;
    } //nur falls was beim Lesen schiefgegangen ist
    //Umwandlung in drei Kallibrierwerte ausgehend vom Little Endian
    calib->dig_T1 = (uint16_t)((buf[1] << 8) | buf[0]);
    calib->dig_T2 = (int16_t)((buf[3] << 8) | buf[2]);
    calib->dig_T3 = (int16_t)((buf[5] << 8) | buf[4]);
    return ESP_OK;
}

// Berechnen der Temperatur aus Sensordaten adc_T und Kalibrierwerten calib (siehe BME 280 Datenblatt)
static float bme280_compensate_temp_c(int32_t adc_T, const bme280_calib_t *calib)
{
    double var1 = (((double)adc_T) / 16384.0 - ((double)calib->dig_T1) / 1024.0) * ((double)calib->dig_T2);
    double var2 = ((((double)adc_T) / 131072.0 - ((double)calib->dig_T1) / 8192.0) *
                   (((double)adc_T) / 131072.0 - ((double)calib->dig_T1) / 8192.0)) *
                  ((double)calib->dig_T3);
    double t_fine = var1 + var2;
    return (float)(t_fine / 5120.0);
}

// Temperaturdaten aus Registern 0XFA 0XFB und 0XFC auslesen, zu einem Wert zusammenfügen und mit Kallibrierung verrechnen
static esp_err_t bme280_get_temperature_c(i2c_master_dev_handle_t dev_handle, const bme280_calib_t *calib, float *temp_c) {
    uint8_t buf[3] = {0};
    esp_err_t ret = bme280_read_reg(dev_handle, BME280_REG_TEMP_MSB, buf, sizeof(buf));
    if (ret != ESP_OK) {
        return ret;
    }
    int32_t adc_T = ((int32_t)buf[0] << 12) |  ((int32_t)buf[1] << 4)  | ((int32_t)buf[2] >> 4);
    *temp_c = bme280_compensate_temp_c(adc_T, calib);
    return ESP_OK;

}

// Steuerbefehle schreiben bei OLED (funktiniert über Registeradresse 0x00) -> über cmd steuert man display z.B: an/aus, Helligkeit,... siehe Datenblatt
static esp_err_t oled_write_cmd(i2c_master_dev_handle_t oled_dev, uint8_t cmd) {
    uint8_t buf[2] = {0x00, cmd};
    return i2c_master_transmit(oled_dev, buf, sizeof(buf), pdMS_TO_TICKS(100));
}

//Pixeldaten an den OLED senden (über Register 0x40)
static esp_err_t oled_write_data(i2c_master_dev_handle_t oled_dev, const uint8_t *data, size_t len){
    uint8_t *buf = malloc(len+1); //Platz für 0x40 + Nutzdaten
    if(!buf) {
        return ESP_ERR_NO_MEM;
    }
    buf[0] = 0x40;
    memcpy(&buf[1], data, len); // kopiert die Daten in buf rein ab buf[1]
    esp_err_t ret = i2c_master_transmit(oled_dev, buf, len + 1, pdMS_TO_TICKS(100));
    free(buf);
    return ret;
}

void app_main(void)
{
    i2c_master_bus_handle_t bus_handle = NULL;
    i2c_master_dev_handle_t bme280_dev = NULL;
    ESP_ERROR_CHECK(i2c_master_init(&bus_handle));
    ESP_ERROR_CHECK(bme280_add_device(bus_handle, &bme280_dev));
    uint8_t chip_id = 0;
    ESP_ERROR_CHECK(bme280_read_reg(bme280_dev, BME280_REG_ID, &chip_id, 1));
    ESP_LOGI(TAG, "Chip-ID: 0x%02X", chip_id);
    bme280_calib_t calib = {0};
    ESP_ERROR_CHECK(bme280_read_temp_calib(bme280_dev, &calib));

    ESP_ERROR_CHECK(bme280_write_reg(bme280_dev, BME280_REG_CTRL_MEAS, BME280_CTRL_MEAS_NORM));
    vTaskDelay(pdMS_TO_TICKS(100));


    // Endlosschleife Temperatur auslesen
    while (1) {
        float temp_c = 0.0f;
        esp_err_t ret = bme280_get_temperature_c(bme280_dev, &calib, &temp_c);
        if(ret == ESP_OK){
            printf("Temperatur: %.2f °C\n", temp_c);
        }
        else {
            ESP_LOGE(TAG, "Fehler beim Lesen: %s", esp_err_to_name(ret));
        }

        vTaskDelay(pdMS_TO_TICKS(2000));
    }

    
}

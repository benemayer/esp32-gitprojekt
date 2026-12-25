#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "sdkconfig.h"

#define LED_GPIO 4
#define Button_GPIO 5

void app_main(void)
{
    gpio_reset_pin(LED_GPIO);
    gpio_reset_pin(Button_GPIO);
    gpio_set_direction(LED_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_direction(Button_GPIO, GPIO_MODE_INPUT);
    gpio_pullup_en(Button_GPIO);
    
    

    
while (1) {
        int knopf = gpio_get_level(Button_GPIO);
        if (knopf == 0){
            gpio_set_level(LED_GPIO, 1);
            printf("Led an \n");
        }
        else {
            printf("Led aus \n");
            gpio_set_level(LED_GPIO, 0);
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }




}



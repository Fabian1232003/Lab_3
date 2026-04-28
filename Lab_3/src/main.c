#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/timer.h"
//#include "esp_task_wdt.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali_scheme.h"
#include "driver/ledc.h"

#include "driver/i2c.h"
#include "esp_log.h"
#include <math.h>
# include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/dac_continuous.h"
#include "driver/dac_oneshot.h"
#include "driver/uart.h"
#include <stdio.h>
#include <string.h>

static adc_oneshot_unit_handle_t adc1_handle;

static adc_cali_handle_t cali_handle;
static adc_cali_handle_t cali2_handle;

#define light   ADC_CHANNEL_4 //32
#define Tem     ADC_CHANNEL_6 // 34


#define In1 14   // menor bit 
#define In2 12
#define In3 25
#define In4 26  // mayor bit 
#define led_1 19
#define led_2 4
#define rele 27
#define disp_2 2
#define disp_3 18
#define ri 16
#define lf 0


#define led_v 26
#define TDX_PIN  1   // TX0 hacia el PC (USB)
#define RDX_PIN  3   // RX0 desde el PC (USB)



int voltage,voltage_t =0;
uint64_t divisor, acumulado=0;
uint64_t acumulado1,divisor1=0;
int ui =0;
uint64_t now,last,last3,lastm=0;
int raw,raw2 =0;
float set_temp=0.0f ;
uint8_t count=0;
float temperatura=25.0f;
int dif=0;
int idx = 0;

bool s=false;
uint64_t step=0;
bool apa=false;

char temp[4] ={0,0,0,0};
// Sentido horario
// Sentido horario (A -> B -> C -> D)
static const uint8_t step_seq_r[4][4] = {
    {0, 1, 1, 1}, // A
    {1, 0, 1, 1}, // B
    {1, 1, 0, 1}, // C
    {1, 1, 1, 0}  // D
};

// Sentido antihorario (D -> C -> B -> A)
static const uint8_t step_seq_i[4][4] = {
    {1, 1, 1, 0}, // D
    {1, 1, 0, 1}, // C
    {1, 0, 1, 1}, // B
    {0, 1, 1, 1}  // A
};

void apagar(void){
    gpio_set_level(In1,1);
    gpio_set_level(In2,1);
    gpio_set_level(In3,1);
    gpio_set_level(In4,1);

}

void encendido(void){
    if (apa){    
        if (s){
            if (now-lastm>step){
                gpio_set_level(In1,step_seq_r[count][0]);
                gpio_set_level(In2,step_seq_r[count][1]);
                gpio_set_level(In3,step_seq_r[count][2]);
                gpio_set_level(In4,step_seq_r[count][3]);

                count ++;
                if (count>3) count=0;
                lastm=now;
            }
        }    
        if (!s){
            if (now-lastm>step){
                gpio_set_level(In1,step_seq_i[count][0]);
                gpio_set_level(In2,step_seq_i[count][1]);
                gpio_set_level(In3,step_seq_i[count][2]);
                gpio_set_level(In4,step_seq_i[count][3]);

                count ++;
                if (count>3) count=0;
                lastm=now;
            }
        }
    }    
    
}

void medir(void){
    adc_oneshot_read(adc1_handle, light, &raw);

    for (int i = 0; i < 60; i++) {
        adc_oneshot_read(adc1_handle, light, &raw);
        acumulado += (uint64_t)raw;
        divisor++;
    }
    adc_cali_raw_to_voltage(cali_handle,acumulado/divisor,&voltage);
    acumulado=0;
    divisor=0;
}



void Temperatura(void){
        adc_oneshot_read(adc1_handle, Tem, &raw2);

    for (int i = 0; i < 60; i++) {
        adc_oneshot_read(adc1_handle, Tem, &raw2);
        acumulado1 += (uint64_t)raw2;
        divisor1++;
    }
    adc_cali_raw_to_voltage(cali2_handle,acumulado1/divisor1,&voltage_t);
    acumulado1=0;
    divisor1=0;
    temperatura= 0.1f *(voltage_t-1140);
}

void luz(void){
    ui= voltage*100/3300;
    if (ui< 20){
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0,(uint32_t)(2.55*100));
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    }
    else if (ui<30){
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, (uint32_t)(2.55*80));
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    }
    else if (ui<40){
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, (uint32_t)(2.55*60));
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    }
    else if (ui<60){
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, (uint32_t)(2.55*50));
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    }
    else if (ui<80){
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, (uint32_t)(2.55*30));
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    }
    else {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);
        ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    }

}

void control (void){

    
    if ( set_temp-1 <= temperatura && temperatura <= set_temp + 1){
        apagar();
        gpio_set_level(rele,1);
        apa=false;
    }
    else if (temperatura < set_temp -1){
        gpio_set_level(rele,1);
        
        s=true;
        step=10000;
        apa=true;
    
    }
    else if  (set_temp +1 < temperatura && temperatura < set_temp + 3){
        gpio_set_level(rele,0);
        
        s=false;
        step=10000;
        apa=true;

    }
    else if  (set_temp+3 <= temperatura && temperatura <= set_temp + 5){
        gpio_set_level(rele,0);
        
        s=false;
        step=3333;
        apa=true;

    }

    else if  (set_temp + 5 < temperatura){
        gpio_set_level(rele,0);
        
        s=false;
        step=1666;
        apa=true;
    }

}

void app_main() {

    gpio_config_t io_conf = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << In1) |
                        (1ULL << In2) |
                        (1ULL << In3) |
                        (1ULL << rele) |
                        (1ULL << In4),
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,     
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);


    uart_config_t uart_config={
        .baud_rate=9600,
        .data_bits=UART_DATA_8_BITS,
        .parity=UART_PARITY_DISABLE,
        .stop_bits=UART_STOP_BITS_1,
        .flow_ctrl=UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_param_config(UART_NUM_0,&uart_config);
    uart_set_pin(UART_NUM_0,TDX_PIN, RDX_PIN,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE);
    uart_driver_install(UART_NUM_0,1024,1024,0,NULL,0);

    timer_config_t timer_config1 = {
        .divider=80,
        .counter_dir=TIMER_COUNT_UP,
        .alarm_en=TIMER_ALARM_DIS,
        .auto_reload=false 
    };

    timer_init(TIMER_GROUP_1,TIMER_0,&timer_config1);
    timer_set_counter_value(TIMER_GROUP_1,TIMER_0,0);
    timer_start(TIMER_GROUP_1,TIMER_0);
    
    // Configurar unidad ADC1
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT_1,
    };
    adc_oneshot_new_unit(&init_config, &adc1_handle);

    // Configurar canal
    adc_oneshot_chan_cfg_t chan_config = {
        .bitwidth = ADC_BITWIDTH_12,
        .atten    = ADC_ATTEN_DB_12,
    };
    adc_oneshot_config_channel(adc1_handle, light, &chan_config);
    adc_oneshot_config_channel(adc1_handle, Tem, &chan_config);
    // Calibración
    adc_cali_line_fitting_config_t cali_config = {
        .unit_id  = ADC_UNIT_1,
        .atten    = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    adc_cali_create_scheme_line_fitting(&cali_config, &cali_handle);
    adc_cali_create_scheme_line_fitting(&cali_config, &cali2_handle);



    ledc_timer_config_t ledc_timer={
        .speed_mode=LEDC_LOW_SPEED_MODE,
        .timer_num=LEDC_TIMER_0,
        .duty_resolution=LEDC_TIMER_8_BIT,
        .freq_hz=500,
        .clk_cfg=LEDC_AUTO_CLK

    };
    ledc_timer_config(&ledc_timer);

    ledc_channel_config_t ledc_channel= {
        .speed_mode =   LEDC_LOW_SPEED_MODE,
        .channel= LEDC_CHANNEL_0,
        .timer_sel= LEDC_TIMER_0,
        .intr_type= LEDC_INTR_DISABLE,
        .gpio_num=led_1,
        .duty=0,
        .hpoint=0
    };

    ledc_channel_config(&ledc_channel);

    while (1){
        timer_get_counter_value(TIMER_GROUP_1,TIMER_0,&now);

        if (now-last>1000000){
            medir();
            luz();
            Temperatura();
            control();
            last=now;
        }
        encendido();

        
        int len = uart_read_bytes(UART_NUM_0, &temp[idx],1,0);
        
        if(len>=1){
            idx++;
            if(idx>=4){
                idx=0;
                for (int i =0;i<4;i ++){
                    temp[i]= (temp[i]& 0x0F);
                }
                set_temp= temp[0]*10.0f+temp[1]*1.0f+temp[3]*0.1f;
                char data_buffer[64];
                sprintf( data_buffer,"\nSET_TEMP: %.1f",set_temp);
                uart_write_bytes(UART_NUM_0,data_buffer,strlen(data_buffer));
                memset(temp, 0, sizeof(temp));
            }
        }

        if (now-last3> 7000000){
            char data_buffer[64];
            sprintf( data_buffer,"\nTemp_actual: %.1f Brillo Actual: %d",temperatura, ui);
            uart_write_bytes(UART_NUM_0,data_buffer,strlen(data_buffer));
            last3=now;
            memset(temp, 0, sizeof(temp));
            idx=0;
        }



     vTaskDelay(1);
    }

    
}
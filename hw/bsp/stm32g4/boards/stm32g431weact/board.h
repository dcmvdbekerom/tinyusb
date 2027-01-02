/*
 * The MIT License (MIT)
 *
 * Copyright (c) 2020, Ha Thach (tinyusb.org)
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 *
 * This file is part of the TinyUSB stack.
 */

/* metadata:
   name: STM32 G431 WeAct
   url: https://www.st.com/en/evaluation-tools/nucleo-g474re.html
*/

#ifndef BOARD_H_
#define BOARD_H_


#ifdef __cplusplus
 extern "C" {
#endif

#include "stm32g4xx_ll_dac.h"
#include "stm32g4xx_ll_gpio.h"
#include "stm32g4xx_ll_spi.h"
#include "stm32g4xx_ll_opamp.h"
#include "stm32g4xx_ll_bus.h"
#include "stm32g4xx_ll_tim.h"
#include "stm32g4xx_ll_dma.h"
#include "stm32g4xx_ll_adc.h"
#include "stm32g4xx_ll_rcc.h"

#include "../peripherals.h"

// G474RE Nucleo does not has usb connection. We need to manually connect
// - PA12 for D+, CN10.12
// - PA11 for D-, CN10.14

// LED
#define LED_PORT              GPIOC
#define LED_PIN               GPIO_PIN_6
#define LED_STATE_ON          1

// Button
#define BUTTON_PORT           GPIOC
#define BUTTON_PIN            GPIO_PIN_13
#define BUTTON_STATE_ACTIVE   1


typedef struct{
    uint32_t func;
    GPIO_TypeDef * port;
    uint32_t pin;
} bsp_analog_pin;

typedef struct{
    DAC_TypeDef * dac;
    bsp_analog_pin out;
    uint16_t value;
} bsp_dac;

typedef struct{
    OPAMP_TypeDef * opamp;
    bsp_analog_pin vinm;
    bsp_analog_pin vinp;
    bsp_analog_pin vout;
    bsp_dac dac;
} bsp_opamp;

typedef struct{
    ADC_TypeDef * adc;
    bsp_analog_pin in;
} bsp_adc;

typedef struct{
    bsp_opamp opa1;
    bsp_opamp opa2;
    bsp_adc adc;
} bsp_analog_pipeline;



#define NUM_ADC 2
ADC_TypeDef* active_ADCs[NUM_ADC];
uint16_t ADC_result[NUM_ADC];
int num_ADCs_configured = 0;


#define LL_OPAMP_OUTPUT 0x00000000
//#define GPIO_PIN_NONE 0x00000000
#define PORT_NONE 0x00000000


//STM32G431: ADC12,  , OPA123
//STM32G473: ADC12345, OPA123456



// bsp_analog_pipeline pipeline_ch1 = {
    // .opa1 = {
        // .opamp = OPAMP1,
        // .vinm = { .func = LL_OPAMP_INPUT_INVERT_IO0, .port = GPIOA, .pin = LL_GPIO_PIN_3},
        // .vinp = { .func = LL_OPAMP_INPUT_NONINVERT_DAC},
        // .vout = { .func = LL_OPAMP_OUTPUT,  .port = GPIOA, .pin = LL_GPIO_PIN_2 },
        // .dac = { 
            // .dac = DAC3,
            // .out = { .func = LL_DAC_CHANNEL_1 }
        // }
    // },
    // .opa2 = {
        // .opamp = OPAMP6,
        // .vinm = { .func = LL_OPAMP_INPUT_INVERT_IO0, .port = GPIOA, .pin = LL_GPIO_PIN_1},
        // .vinp = { .func = LL_OPAMP_INPUT_NONINVERT_DAC },
        // .vout = { .func = LL_OPAMP_OUTPUT, .port = GPIOB, .pin = LL_GPIO_PIN_11},
        // .dac = {
            // .dac = DAC3,
            // .out = { .func = LL_DAC_CHANNEL_1 }
        // }
    // },
    // .adc = {
        // .adc = ADC3,
        // .in = { .func = LL_ADC_CHANNEL_5, .port = GPIOB, .pin = LL_GPIO_PIN_13}
    // }
// };


// bsp_analog_pipeline pipeline_ch2 = {
    // .opa1 = {
        // .opamp = OPAMP3,
        // .vinm = { .func = LL_OPAMP_INPUT_INVERT_IO0, .port = GPIOB, .pin = LL_GPIO_PIN_2},
        // .vinp = { .func = LL_OPAMP_INPUT_NONINVERT_DAC},
        // .vout = { .func = LL_OPAMP_OUTPUT,  .port = GPIOB, .pin = LL_GPIO_PIN_1 },
        // .dac = { 
            // .dac = DAC3,
            // .out = { .func = LL_DAC_CHANNEL_2 }
        // }
    // },
    // .opa2 = {
        // .opamp = OPAMP2,
        // .vinm = { .func = LL_OPAMP_INPUT_INVERT_IO0, .port = GPIOA, .pin = LL_GPIO_PIN_1},
        // .vinp = { .func = LL_OPAMP_INPUT_NONINVERT_IO0, .port = GPIOA, .pin = LL_GPIO_PIN_7},
        // .vout = { .func = LL_OPAMP_OUTPUT, .port = GPIOA, .pin = LL_GPIO_PIN_6},
        // .dac = {
            // .dac = DAC1,
            // .out = { .func = LL_DAC_CHANNEL_1, .port = GPIOA, .pin = LL_GPIO_PIN_4 }
        // }
    // },
    // .adc = {
        // .adc = ADC2,
        // .in = { .func = LL_ADC_CHANNEL_5, .port = GPIOC, .pin = LL_GPIO_PIN_4}
    // }
// };
    
// bsp_analog_pipeline pipeline_ch3 = {
    // .opa1 = {
        // .opamp = OPAMP4,
        // .vinm = { .func = LL_OPAMP_INPUT_INVERT_IO0, .port = GPIOB, .pin = LL_GPIO_PIN_10},
        // .vinp = { .func = LL_OPAMP_INPUT_NONINVERT_DAC},
        // .vout = { .func = LL_OPAMP_OUTPUT,  .port = GPIOB, .pin = LL_GPIO_PIN_12 },
        // .dac = { 
            // .dac = DAC4,
            // .out = { .func = LL_DAC_CHANNEL_1 }
        // }
    // },
    // .opa2 = {
        // .opamp = OPAMP5,
        // .vinm = { .func = LL_OPAMP_INPUT_INVERT_IO0, .port = GPIOB, .pin = LL_GPIO_PIN_15},
        // .vinp = { .func = LL_OPAMP_INPUT_NONINVERT_DAC },
        // .vout = { .func = LL_OPAMP_OUTPUT, .port = GPIOA, .pin = LL_GPIO_PIN_9},
        // .dac = {
            // .dac = DAC4,
            // .out = { .func = LL_DAC_CHANNEL_2 }
        // }
    // },
    // .adc = {
        // .adc = ADC5,
        // .in = { .func = LL_ADC_CHANNEL_2, .port = GPIOA, .pin = LL_GPIO_PIN_9}
    // }
// };

////////////////////// legacy

// bsp_adc legacy_adc = {
    // .adc = ADC2,
    // .in = { .func = LL_ADC_CHANNEL_15, .port = GPIOB, . pin = LL_GPIO_PIN_15}
// };

// bsp_adc legacy_adc = {
    // .adc = ADC1,
    // .in = { .func = LL_ADC_CHANNEL_5, .port = GPIOB, . pin = LL_GPIO_PIN_14}
// };

bsp_analog_pipeline test_pipeline = {
    .opa1 = {
        .opamp = OPAMP1,
        .vinm = { .func = LL_OPAMP_INPUT_INVERT_IO0, .port = GPIOA, .pin = LL_GPIO_PIN_3},
        .vinp = { .func = LL_OPAMP_INPUT_NONINVERT_DAC},
        //.vinp = { .func = LL_OPAMP_INPUT_NONINVERT_IO0, .port = GPIOB, .pin = LL_GPIO_PIN_0},
        .vout = { .func = LL_OPAMP_OUTPUT,  .port = GPIOA, .pin = LL_GPIO_PIN_2 },
        .dac = { 
            .dac = DAC3,
            .out = { .func = LL_DAC_CHANNEL_1 },
            .value = 0x800
        }
    },
    // .opa2 = {
        // .opamp = OPAMP2,
        // .vinm = { .func = LL_OPAMP_INPUT_INVERT_IO0, .port = GPIOA, .pin = LL_GPIO_PIN_1},
        // .vinp = { .func = LL_OPAMP_INPUT_NONINVERT_IO0, .port = GPIOA, .pin = LL_GPIO_PIN_7},
        // .vout = { .func = LL_OPAMP_OUTPUT, .port = GPIOA, .pin = LL_GPIO_PIN_6},
        // .dac = {
            // .dac = DAC1,
            // .out = { .func = LL_DAC_CHANNEL_1, .port = GPIOA, .pin = LL_GPIO_PIN_4 }
        // }
    // },
    .adc = {
        .adc = ADC1,
        .in = { .func = LL_ADC_CHANNEL_5, .port = GPIOB, .pin = LL_GPIO_PIN_14 }
    }
};


bsp_analog_pipeline test_pipeline2 = {
    // .opa1 = {
        // .opamp = OPAMP1,
        // .vinm = { .func = LL_OPAMP_INPUT_INVERT_IO0, .port = GPIOA, .pin = LL_GPIO_PIN_3},
        // .vinp = { .func = LL_OPAMP_INPUT_NONINVERT_DAC},
        // //.vinp = { .func = LL_OPAMP_INPUT_NONINVERT_IO0, .port = GPIOB, .pin = LL_GPIO_PIN_0},
        // .vout = { .func = LL_OPAMP_OUTPUT,  .port = GPIOA, .pin = LL_GPIO_PIN_2 },
        // .dac = { 
            // .dac = DAC3,
            // .out = { .func = LL_DAC_CHANNEL_1 },
            // .value = 0x800
        // }
    // },
    // .opa2 = {
        // .opamp = OPAMP2,
        // .vinm = { .func = LL_OPAMP_INPUT_INVERT_IO0, .port = GPIOA, .pin = LL_GPIO_PIN_1},
        // .vinp = { .func = LL_OPAMP_INPUT_NONINVERT_IO0, .port = GPIOA, .pin = LL_GPIO_PIN_7},
        // .vout = { .func = LL_OPAMP_OUTPUT, .port = GPIOA, .pin = LL_GPIO_PIN_6},
        // .dac = {
            // .dac = DAC1,
            // .out = { .func = LL_DAC_CHANNEL_1, .port = GPIOA, .pin = LL_GPIO_PIN_4 }
        // }
    // },
    .adc = {
        .adc = ADC2,
        .in = { .func = LL_ADC_CHANNEL_4, .port = GPIOA, .pin = LL_GPIO_PIN_7 }
    }
};



// DAC
#define DAC_ENABLE

// // UART Enable for STLink VCOM
// #define UART_ID               11
// #define UART_GPIO_PORT        GPIOA
// #define UART_GPIO_AF          GPIO_AF12_LPUART1
// #define UART_TX_PIN           GPIO_PIN_2
// #define UART_RX_PIN           GPIO_PIN_3

//#define BSP_OSC_EXT

#ifdef BSP_OSC_EXT

#define BSP_HSE_STATE RCC_HSE_ON
#define BSP_HSI_STATE RCC_HSI_OFF
#define BSP_PLL_SOURCE RCC_PLLSOURCE_HSE
#define BSP_PLL_M RCC_PLLM_DIV2

#else //BSP_OSC_INT

#define BSP_HSE_STATE RCC_HSE_OFF
#define BSP_HSI_STATE RCC_HSI_ON
#define BSP_PLL_SOURCE RCC_PLLSOURCE_HSI
#define BSP_PLL_M RCC_PLLM_DIV4

#endif //OSC_EXT



//--------------------------------------------------------------------+
// RCC Clock
//--------------------------------------------------------------------+

static inline void board_clock_init(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  // Configure the main internal regulator output voltage
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);


  // Initializes the CPU, AHB and APB buses clocks
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48 | RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState       = BSP_HSI_STATE;
  RCC_OscInitStruct.HSEState       = BSP_HSE_STATE;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.HSI48State     = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource  = BSP_PLL_SOURCE;
  RCC_OscInitStruct.PLL.PLLM       = BSP_PLL_M;
  RCC_OscInitStruct.PLL.PLLN       = 75;
  RCC_OscInitStruct.PLL.PLLP       = RCC_PLLP_DIV5; //ADCCLK =  60MHz
  RCC_OscInitStruct.PLL.PLLQ       = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR       = RCC_PLLR_DIV2; //SYSCLK = 150MHz
  HAL_RCC_OscConfig(&RCC_OscInitStruct);

  // Initializes the CPU, AHB and APB buses clocks
  RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_8);

  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USB;
  PeriphClkInit.UsbClockSelection    = RCC_USBCLKSOURCE_HSI48;
  HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) ;

#if 1 // TODO need to check if USB clock is enabled
  /* Enable HSI48 */
  memset(&RCC_OscInitStruct, 0, sizeof(RCC_OscInitStruct));

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI48;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  HAL_RCC_OscConfig(&RCC_OscInitStruct);

  /*Enable CRS Clock*/
  RCC_CRSInitTypeDef RCC_CRSInitStruct= {0};
  __HAL_RCC_CRS_CLK_ENABLE();

  /* Default Synchro Signal division factor (not divided) */
  RCC_CRSInitStruct.Prescaler = RCC_CRS_SYNC_DIV1;

  /* Set the SYNCSRC[1:0] bits according to CRS_Source value */
  RCC_CRSInitStruct.Source = RCC_CRS_SYNC_SOURCE_USB;

  /* HSI48 is synchronized with USB SOF at 1KHz rate */
  RCC_CRSInitStruct.ReloadValue =  __HAL_RCC_CRS_RELOADVALUE_CALCULATE(48000000, 1000);
  RCC_CRSInitStruct.ErrorLimitValue = RCC_CRS_ERRORLIMIT_DEFAULT;

  /* Set the TRIM[5:0] to the default value */
  RCC_CRSInitStruct.HSI48CalibrationValue = RCC_CRS_HSI48CALIBRATION_DEFAULT;

  /* Start automatic synchronization */
  HAL_RCCEx_CRSConfig(&RCC_CRSInitStruct);
#endif

    // // Enable MCO on pin A8:
    // __HAL_RCC_GPIOA_CLK_ENABLE();

    // GPIO_InitTypeDef GPIO_InitStruct = {0};
    // GPIO_InitStruct.Pin = GPIO_PIN_8;
    // GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    // GPIO_InitStruct.Pull = GPIO_NOPULL;
    // GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH; // Crucial for 170MHz G4 clock speeds
    // GPIO_InitStruct.Alternate = GPIO_AF0_MCO;         // AF0 maps to MCO on STM32G4
    // HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    // // HAL_RCC_MCOConfig(RCC_MCO1, RCC_MCO1SOURCE_SYSCLK, RCC_MCODIV_4); 
    // HAL_RCC_MCOConfig(RCC_MCO1, RCC_MCO1SOURCE_HSI, RCC_MCODIV_1); 

}


static void enable_analog_pin(bsp_analog_pin* analog){
    if (!analog->port) return;
 
    enable_gpio_clk(analog->port);
    LL_GPIO_SetPinPull(analog->port, analog->pin, LL_GPIO_PULL_NO);
    LL_GPIO_SetPinMode(analog->port, analog->pin, LL_GPIO_MODE_ANALOG);
}

static inline void DAC_init(bsp_dac* DAC_struct)
{
    if (!DAC_struct->dac) return;
    
    enable_dac_clk(DAC_struct->dac);
    
    LL_DAC_Disable(DAC_struct->dac, DAC_struct->out.func);
    
    LL_DAC_SetTriggerSource(DAC_struct->dac, DAC_struct->out.func, LL_DAC_TRIG_SOFTWARE);
    LL_DAC_SetOutputBuffer(DAC_struct->dac, DAC_struct->out.func, LL_DAC_OUTPUT_BUFFER_DISABLE);
    if (DAC_struct->out.port){
        enable_analog_pin(&DAC_struct->out);
        LL_DAC_SetOutputConnection(DAC_struct->dac, DAC_struct->out.func, LL_DAC_OUTPUT_CONNECT_GPIO);
    }
    else{
        LL_DAC_SetOutputConnection(DAC_struct->dac, DAC_struct->out.func, LL_DAC_OUTPUT_CONNECT_INTERNAL);
    }

    LL_DAC_Enable(DAC_struct->dac, DAC_struct->out.func);
    
    LL_DAC_ConvertData12RightAligned(DAC_struct->dac, DAC_struct->out.func, DAC_struct->value);
    LL_DAC_TrigSWConversion(DAC_struct->dac, DAC_struct->out.func);
    
}


static void OPAMP_Init(bsp_opamp* opamp_struct)
{
    if (!opamp_struct->opamp) return;
    
    LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_SYSCFG);
    
    
    LL_OPAMP_Disable(opamp_struct->opamp);
    LL_OPAMP_SetPowerMode(opamp_struct->opamp, LL_OPAMP_POWERMODE_NORMAL);
    
    enable_analog_pin(&opamp_struct->vinm);
    LL_OPAMP_SetInputInverting(opamp_struct->opamp, opamp_struct->vinm.func);
    
    enable_analog_pin(&opamp_struct->vinp);
    LL_OPAMP_SetInputNonInverting(opamp_struct->opamp, opamp_struct->vinp.func);
    
    enable_analog_pin(&opamp_struct->vout);
    //LL_OPAMP_SetFunctionalMode(opamp_struct->opamp, LL_OPAMP_MODE_FOLLOWER);
    LL_OPAMP_SetFunctionalMode(opamp_struct->opamp, LL_OPAMP_MODE_PGA_IO0_BIAS);
    LL_OPAMP_SetPGAGain(opamp_struct->opamp, LL_OPAMP_PGA_GAIN_4_OR_MINUS_3);    
    LL_OPAMP_SetInternalOutput(opamp_struct->opamp, LL_OPAMP_INTERNAL_OUPUT_DISABLED);
    
    // init DAC associated with this opamp
    DAC_init(&opamp_struct->dac);

    // opamp_struct->opamp->CSR &= ~OPAMP_CSR_CALON;
    LL_OPAMP_Enable(opamp_struct->opamp);
 
}

// #define  SIG_PINS_CH1 (LL_GPIO_PIN_4 | LL_GPIO_PIN_6) //B
// #define  SIG_PINS_CH2 (LL_GPIO_PIN_7 | LL_GPIO_PIN_8) //B
// #define GAIN_PINS_CH2 (LL_GPIO_PIN_8 | LL_GPIO_PIN_9) //A

// static void GPIO_Output_Init(void)
// {
    // /* Enable GPIOA and GPIOB clocks */
    // LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOA);
    // LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOB);

    // /* Set output levels LOW before enabling output mode */
    // LL_GPIO_ResetOutputPin(GPIOA, GAIN_PINS_CH2);
    // LL_GPIO_ResetOutputPin(GPIOB, SIG_PINS_CH1|SIG_PINS_CH2);

    // LL_GPIO_InitTypeDef gpio_init = {0};
    
    // gpio_init.Mode = LL_GPIO_MODE_OUTPUT;
    // gpio_init.Speed = LL_GPIO_SPEED_FREQ_LOW;
    // gpio_init.OutputType = LL_GPIO_OUTPUT_PUSHPULL;
    // gpio_init.Pull = LL_GPIO_PULL_NO;
  
    // gpio_init.Pin = GAIN_PINS_CH2;
    // LL_GPIO_Init(GPIOA, &gpio_init);
    
    // gpio_init.Pin = SIG_PINS_CH1|SIG_PINS_CH2;
    // LL_GPIO_Init(GPIOB, &gpio_init);
// }

#define SPI1_SCK_PIN  LL_GPIO_PIN_3  //B
#define SPI1_MISO_PIN LL_GPIO_PIN_4  //B
#define SPI1_MOSI_PIN LL_GPIO_PIN_5  //B
#define SPI1_NSS_PIN  LL_GPIO_PIN_15 //A

static inline void SPI_init(void){
    // LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOA);
    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOB);
    LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_SPI1);

    LL_GPIO_InitTypeDef gpio_init = {0};
    gpio_init.Speed = LL_GPIO_SPEED_FREQ_VERY_HIGH;
    gpio_init.OutputType = LL_GPIO_OUTPUT_PUSHPULL;
    gpio_init.Pull = LL_GPIO_PULL_NO;
    gpio_init.Alternate = LL_GPIO_AF_5;  
    gpio_init.Mode = LL_GPIO_MODE_ALTERNATE;
    
    gpio_init.Pin = SPI1_SCK_PIN|SPI1_MOSI_PIN|SPI1_MISO_PIN;
    LL_GPIO_Init(GPIOB, &gpio_init);
    
    // gpio_init.Pin = SPI1_NSS_PIN;
    // LL_GPIO_Init(GPIOA, &gpio_init);
    


    LL_SPI_InitTypeDef spi_init = {0};
    
    spi_init.TransferDirection  = LL_SPI_FULL_DUPLEX;
    spi_init.Mode               = LL_SPI_MODE_MASTER;
    spi_init.DataWidth          = LL_SPI_DATAWIDTH_16BIT;
    spi_init.ClockPolarity      = LL_SPI_POLARITY_LOW;
    spi_init.ClockPhase         = LL_SPI_PHASE_1EDGE; // LL_SPI_PHASE_2EDGE
    spi_init.NSS                = LL_SPI_NSS_HARD_OUTPUT ;
    spi_init.BaudRate           = LL_SPI_BAUDRATEPRESCALER_DIV8;
    spi_init.BitOrder           = LL_SPI_MSB_FIRST;
    spi_init.CRCCalculation     = LL_SPI_CRCCALCULATION_DISABLE;
    
    
    // LL_GPIO_SetOutputPin(GPIOA, SPI1_NSS_PIN);

    LL_SPI_Init(SPI1, &spi_init);
    LL_SPI_Enable(SPI1);
    
}





static inline void timer_init(void){

    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM2);
    // LL_TIM_SetPrescaler(TIM2, 424);
    LL_TIM_SetPrescaler(TIM2, 375-1);

    LL_TIM_SetAutoReload(TIM2, 1);
    LL_TIM_SetTriggerOutput(TIM2, LL_TIM_TRGO_UPDATE);


    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM3);
    LL_TIM_SetPrescaler(TIM3, 0);
    LL_TIM_SetAutoReload(TIM3, 10000 - 1);
    
    LL_TIM_SetTriggerInput(TIM3, LL_TIM_TS_ITR1);
    LL_TIM_SetSlaveMode(TIM3, LL_TIM_CLOCKSOURCE_EXT_MODE1); 



    // Enable the TIM2 peripheral clock if not done already
    //PB10 = AF1 = TIM2_CH3
    
    LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_GPIOB);
    LL_GPIO_InitTypeDef gpio_init = {0};
    gpio_init.Pin        = LL_GPIO_PIN_10;
    gpio_init.Mode       = LL_GPIO_MODE_ALTERNATE;
    gpio_init.Speed      = LL_GPIO_SPEED_FREQ_VERY_HIGH; // Clean clock edges
    gpio_init.OutputType = LL_GPIO_OUTPUT_PUSHPULL;
    gpio_init.Pull       = LL_GPIO_PULL_NO;
    gpio_init.Alternate  = LL_GPIO_AF_1; // AF1 maps PB10 to TIM2_CH3
    LL_GPIO_Init(GPIOB, &gpio_init);
    
    LL_TIM_OC_InitTypeDef tim_oc_init = {0};
    tim_oc_init.OCMode       = LL_TIM_OCMODE_PWM1;       // Flip state on match
    tim_oc_init.OCState      = LL_TIM_OCSTATE_ENABLE;      // Pin output active
    tim_oc_init.OCPolarity   = LL_TIM_OCPOLARITY_HIGH;     // Active high
    tim_oc_init.CompareValue = 1;                          // Toggle at the start of period

    LL_TIM_OC_Init(TIM2, LL_TIM_CHANNEL_CH3, &tim_oc_init);
    LL_TIM_OC_DisablePreload(TIM2, LL_TIM_CHANNEL_CH3);
    LL_TIM_CC_EnableChannel(TIM2, LL_TIM_CHANNEL_CH3);

    LL_TIM_EnableCounter(TIM3);
    // LL_TIM_EnableCounter(TIM2); //toggle this in software to turn acquisition on or off
}

//ch1_adc = bsp_adc(ADC3, bsp_analog_pin(ADC3_IN5, PORTB, PIN13));

static void init_ADC_clock(ADC_TypeDef * ADCx){
    static int reset_complete = 0; 
    LL_ADC_Disable(ADCx); 
    
    
    
     // Enable PLLP (RCC->PLLCFGR_PLLPEN = 1)
    LL_RCC_PLL_EnableDomain_ADC();
    
    if (__LL_ADC_COMMON_INSTANCE(ADCx) == ADC12_COMMON){
        
        if (!(reset_complete & 1)){ 
            LL_AHB2_GRP1_ForceReset(LL_AHB2_GRP1_PERIPH_ADC12); //TODO: really needed?
            LL_AHB2_GRP1_ReleaseReset(LL_AHB2_GRP1_PERIPH_ADC12);
            reset_complete |= 1;
        }
    
        // Select PLLP as ADC12 kernel source (RCC->CCIPR_ADC12SEL = 0x1)
        LL_RCC_SetADCClockSource(LL_RCC_ADC12_CLKSOURCE_PLL); 
    
        // Enable ADC clock (RCC->AHB2ENR-ADC12EN = 1)
        LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_ADC12);
    }
    #if defined(ADC345_COMMON)
    else { //__LL_ADC_COMMON_INSTANCE(ADCx) == ADC345_COMMON
    
        if (!(reset_complete & 2)){
            LL_AHB2_GRP1_ForceReset(LL_AHB2_GRP1_PERIPH_ADC345); //TODO: really needed?
            LL_AHB2_GRP1_ReleaseReset(LL_AHB2_GRP1_PERIPH_ADC345);
            reset_copmlete |= 2;
        }

        // Select PLLP as ADC12 kernel source (RCC->CCIPR_ADC345SEL = 0x1)
        LL_RCC_SetADCClockSource(LL_RCC_ADC345_CLKSOURCE_PLL); 
    
        // Enable ADC clock (RCC->AHB2ENR-ADC345EN = 1)
        LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_ADC345);
    }
    #endif /* ADC345_COMMON */

    // Set kernel clock /1 as source (ADC12_Common->CCR_CKMODE & ADC12_Common->CCR_PRESC)
    LL_ADC_SetCommonClock(__LL_ADC_COMMON_INSTANCE(ADCx), LL_ADC_CLOCK_ASYNC_DIV1); 


}



inline static uint32_t get_dma_req(ADC_TypeDef * ADCx){

    if (ADCx == ADC1) return LL_DMAMUX_REQ_ADC1;
    if (ADCx == ADC2) return LL_DMAMUX_REQ_ADC2;
    #if defined(ADC345_COMMON)
    if (ADCx == ADC3) return LL_DMAMUX_REQ_ADC3;
    if (ADCx == ADC4) return LL_DMAMUX_REQ_ADC4;
    if (ADCx == ADC5) return LL_DMAMUX_REQ_ADC5;
    #endif /* ADC345_COMMON */
    return LL_DMAMUX_REQ_ADC1;
};




static void calibrate_ADC(ADC_TypeDef* ADCx)
{
    
    //Disable deep power down and enable regulator
    LL_ADC_DisableDeepPowerDown(ADCx); // 1. Exit Deep-power-down mode by clearing DEEPPWD bit.   
    LL_ADC_EnableInternalRegulator(ADCx); // 2. Enable the ADC voltage regulator by setting ADVREGEN.
    for(volatile uint32_t i = 0; i < (20 * SystemCoreClock / 1000 / 1000); i++); //20 us wait
    
    //Calibrate ADC
    // board_led_write(1);
    LL_ADC_StartCalibration(ADCx, LL_ADC_SINGLE_ENDED);
    while (LL_ADC_IsCalibrationOnGoing(ADCx)); // Wait for calibration to finish
    // board_led_write(0);
    for(volatile uint32_t i = 0; i < 100; i++); // Delay post-calibration (~4 ADC clock cycles)

}


static void init_ADC(bsp_adc* ADC_struct){

    if (!ADC_struct->adc) return;
    
    init_ADC_clock(ADC_struct->adc);
    
    calibrate_ADC(ADC_struct->adc);
    
    // Set pin PB14 to analog channel 5
    enable_analog_pin(&ADC_struct->in);
    
    //Set data type and power mode
    LL_ADC_InitTypeDef ADC_InitStruct = {0};
    ADC_InitStruct.Resolution = LL_ADC_RESOLUTION_12B;
    ADC_InitStruct.DataAlignment = LL_ADC_DATA_ALIGN_RIGHT;
    ADC_InitStruct.LowPowerMode = LL_ADC_LP_MODE_NONE;
    LL_ADC_Init(ADC_struct->adc, &ADC_InitStruct);

    // 3. Configure for Software Trigger + Continuous Mode
    LL_ADC_REG_InitTypeDef ADC_REG_InitStruct = {0};
    ADC_REG_InitStruct.TriggerSource    = LL_ADC_REG_TRIG_SOFTWARE;
    ADC_REG_InitStruct.SequencerLength  = LL_ADC_REG_SEQ_SCAN_DISABLE;
    ADC_REG_InitStruct.ContinuousMode   = LL_ADC_REG_CONV_CONTINUOUS; // Automatically loop conversions
    ADC_REG_InitStruct.DMATransfer      = LL_ADC_REG_DMA_TRANSFER_UNLIMITED; //LL_ADC_REG_DMA_TRANSFER_UNLIMITED; 
    ADC_REG_InitStruct.Overrun          = LL_ADC_REG_OVR_DATA_OVERWRITTEN; // LL_ADC_REG_OVR_DATA_PRESERVED;
    LL_ADC_REG_Init(ADC_struct->adc, &ADC_REG_InitStruct);

    LL_ADC_REG_SetSequencerRanks(ADC_struct->adc, LL_ADC_REG_RANK_1, ADC_struct->in.func); //PB14
    
    LL_ADC_SetChannelSamplingTime(ADC_struct->adc, ADC_struct->in.func, LL_ADC_SAMPLINGTIME_2CYCLES_5); 



    // //2. Configure the Hardware Oversampler
    // //Set 16x oversampling ratio and shift right by 4 bits to scale back to 12-bit/16-bit bounds
    
    LL_ADC_ConfigOverSamplingRatioShift(ADC_struct->adc, LL_ADC_OVS_RATIO_16, LL_ADC_OVS_SHIFT_RIGHT_4);
    
    // //Configure behavior: All 16 conversions are run sequentially upon continuous triggering
    LL_ADC_SetOverSamplingScope(ADC_struct->adc, LL_ADC_OVS_GRP_REGULAR_CONTINUED); //
    
    LL_ADC_Enable(ADC_struct->adc);
    
    active_ADCs[num_ADCs_configured++] = ADC_struct->adc;

}



static void init_ADC_DMA(ADC_TypeDef* ADCx, DMA_TypeDef* DMAx, uint32_t ch, volatile uint16_t* buf){ 

 //ENABLE DMA
    
    //STM32G431 32kB is category 2 device
    //DMAMUX channels 0 to  5 are connected to DMA1 channels 1 to 6
    //DMAMUX channels 6 to 11 are connected to DMA2 channels 1 to 6
    if (DMAx == DMA1){
        LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_DMA1);
    }
    else{
        LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_DMA2);
    }
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_DMAMUX1);
    
    LL_DMA_InitTypeDef dma_init_struct = {0};
    
    uint32_t dma_req = get_dma_req(ADCx);
    
    dma_init_struct.PeriphOrM2MSrcAddress   = (uint32_t)&(ADCx->DR);
    dma_init_struct.MemoryOrM2MDstAddress   = (uint32_t)buf;
    dma_init_struct.Direction               = LL_DMA_DIRECTION_PERIPH_TO_MEMORY;
    dma_init_struct.Mode                    = LL_DMA_MODE_CIRCULAR;
    dma_init_struct.PeriphOrM2MSrcIncMode   = LL_DMA_PERIPH_NOINCREMENT;
    dma_init_struct.MemoryOrM2MDstIncMode   = LL_DMA_MEMORY_NOINCREMENT;
    dma_init_struct.PeriphOrM2MSrcDataSize  = LL_DMA_PDATAALIGN_HALFWORD;
    dma_init_struct.MemoryOrM2MDstDataSize  = LL_DMA_MDATAALIGN_HALFWORD;
    dma_init_struct.NbData                  = 1;
    dma_init_struct.PeriphRequest           = dma_req;
    dma_init_struct.Priority                = LL_DMA_PRIORITY_HIGH;

    LL_DMA_DisableChannel(DMAx, ch);
    LL_DMA_Init(DMAx, ch, &dma_init_struct);
    LL_DMA_EnableChannel(DMAx, ch);

}


static void DAC_waveform(bsp_dac * DAC_struct, uint32_t trg_src)
{
    
    DAC_init(DAC_struct);
    
    DAC_TypeDef* DACx = DAC_struct->dac;
    uint32_t ch = DAC_struct->out.func;
    
    LL_DAC_Disable(DACx, ch);//LL_DAC_CHANNEL_1);
    LL_DAC_SetTriggerSource(DACx, ch, trg_src);
    LL_DAC_SetWaveAutoGeneration(DACx, ch, LL_DAC_WAVE_AUTO_GENERATION_TRIANGLE);
    LL_DAC_SetWaveTriangleAmplitude(DACx, ch, LL_DAC_TRIANGLE_AMPLITUDE_1023);
    //LL_DAC_SetOutputBuffer(DACx, LL_DAC_CHANNEL_1, LL_DAC_OUTPUT_BUFFER_DISABLE);
    //LL_DAC_SetOutputConnection(DACx, LL_DAC_CHANNEL_1, LL_DAC_OUTPUT_CONNECT_GPIO);

    LL_DAC_Enable(DACx, ch);//LL_DAC_CHANNEL_1);
    LL_DAC_EnableTrigger(DACx, ch);//LL_DAC_CHANNEL_1);

    /* Set baseline offset (0 = 0V..3.3V full swing; e.g. 1536 for ~1.24V..2.06V with AMP_1023) */
    LL_DAC_ConvertData12RightAligned(DACx, ch, DAC_struct->value);


}

static void init_timer(TIM_TypeDef * TIMx, LL_TIM_InitTypeDef * init, uint32_t trgo){
    enable_tim_clk(TIMx);
    LL_TIM_SetPrescaler(TIMx, init->Prescaler); //0
    LL_TIM_SetAutoReload(TIMx, init->Autoreload); //183 - 1
    LL_TIM_SetTriggerOutput(TIMx, trgo); //LL_TIM_TRGO_UPDATE
    LL_TIM_EnableCounter(TIMx);
    
}

static inline void board_vbus_sense_init(void)
{
  // Enable VBUS sense (B device) via pin PA9
}

#ifdef __cplusplus
 }
#endif

#endif /* BOARD_H_ */

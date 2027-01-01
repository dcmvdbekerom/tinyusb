/*
 * The MIT License (MIT)
 *
 * Copyright (c) 2019 Ha Thach (tinyusb.org)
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
   manufacturer: STMicroelectronics
*/

#include "stm32g4xx_hal.h"
#include "stm32g4xx_ll_bus.h"

#include "bsp/board_api.h"
#include "board.h"

#ifdef UART_ID
  #if UART_ID == 1
    #define USARTn            USART1
    #define UARTn_CLK_ENABLE  __HAL_RCC_USART1_CLK_ENABLE
  #elif UART_ID == 2
    #define USARTn            USART2
    #define UARTn_CLK_ENABLE  __HAL_RCC_USART2_CLK_ENABLE
  #elif UART_ID == 3
    #define USARTn            USART3
    #define UARTn_CLK_ENABLE  __HAL_RCC_USART3_CLK_ENABLE
  #elif UART_ID == 11
    #define USARTn            LPUART1
    #define UARTn_CLK_ENABLE  __HAL_RCC_LPUART1_CLK_ENABLE
  #endif
#endif

//--------------------------------------------------------------------+
// Forward USB interrupt events to TinyUSB IRQ Handler
//--------------------------------------------------------------------+
void USB_HP_IRQHandler(void) {
  tud_int_handler(0);
}

void USB_LP_IRQHandler(void) {
  tud_int_handler(0);
}

extern volatile uint8_t DMA_transfer_interrupt_flag;

void DMA1_Channel1_IRQHandler(void){
    if (LL_DMA_IsActiveFlag_HT1(DMA1)){
      LL_DMA_ClearFlag_HT1(DMA1);
      DMA_transfer_interrupt_flag = 1;
    }
    if (LL_DMA_IsActiveFlag_TC1(DMA1)){  
      LL_DMA_ClearFlag_TC1(DMA1);
      DMA_transfer_interrupt_flag = 2;
    }
}

// USB wakeup EXTI IRQ is not enabled by the fsdev driver (see fsdev_stm32.h);
// restore when STOP-mode wakeup is implemented.
//void USBWakeUp_IRQHandler(void) {
//  tud_int_handler(0);
//}

// USB PD
void UCPD1_IRQHandler(void) {
  tuc_int_handler(0);
}

//--------------------------------------------------------------------+
// MACRO TYPEDEF CONSTANT ENUM
//--------------------------------------------------------------------+
#ifdef UART_ID
UART_HandleTypeDef UartHandle;
#endif

void board_init(void) {
  HAL_Init();
  board_clock_init();
  
  OPAMP_Init(&test_pipeline.opa1);
  
  // SPI_init();
  timer_init();
  
  /* 4. Configure TIM6 for ~819 kHz TRGO (150 MHz / 183 = 819.67 kHz -> ~100.1 Hz triangle) */
  init_timer(TIM6, &(LL_TIM_InitTypeDef){.Prescaler = 0, .Autoreload = 100 - 1}, LL_TIM_TRGO_UPDATE);
  DAC_waveform(&(bsp_dac){
                   .dac = DAC1, 
                   .out = { .func = LL_DAC_CHANNEL_1, .port = GPIOA, .pin = LL_GPIO_PIN_3 }, 
                   .value = 0x1000/2 - 0x0400/2},  
               LL_DAC_TRIG_EXT_TIM6_TRGO
               );
  init_timer(TIM7, &(LL_TIM_InitTypeDef){.Prescaler = 0, .Autoreload = 128 - 1}, LL_TIM_TRGO_UPDATE);
  DAC_waveform(&(bsp_dac){
                   .dac = DAC1, 
                   .out = { .func = LL_DAC_CHANNEL_2, .port = GPIOA, .pin = LL_GPIO_PIN_5 }, 
                   .value = 0x1000/2 - 0x0400/2},  
               LL_DAC_TRIG_EXT_TIM7_TRGO
               );
                             
               
               
               
               

  // // Enable All GPIOs clocks
  // __HAL_RCC_GPIOA_CLK_ENABLE();
  // __HAL_RCC_GPIOB_CLK_ENABLE();
  // __HAL_RCC_GPIOC_CLK_ENABLE();
  // __HAL_RCC_GPIOD_CLK_ENABLE();
  // __HAL_RCC_GPIOE_CLK_ENABLE();
  // __HAL_RCC_GPIOG_CLK_ENABLE();

  
#if CFG_TUSB_OS == OPT_OS_NONE
  // 1ms tick timer
  SysTick_Config(SystemCoreClock / 1000);
#elif CFG_TUSB_OS == OPT_OS_FREERTOS
  // Explicitly disable systick to prevent its ISR from running before scheduler start
  SysTick->CTRL &= ~1U;

  // If freeRTOS is used, IRQ priority is limit by max syscall ( smaller is higher )
  NVIC_SetPriority(USB_HP_IRQn, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY);
  NVIC_SetPriority(USB_LP_IRQn, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY);
  //NVIC_SetPriority(USBWakeUp_IRQn, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY);
#endif

  GPIO_InitTypeDef GPIO_InitStruct;

  // LED
  memset(&GPIO_InitStruct, 0, sizeof(GPIO_InitStruct));
  GPIO_InitStruct.Pin = LED_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(LED_PORT, &GPIO_InitStruct);

  board_led_write(false);

  // Button
  memset(&GPIO_InitStruct, 0, sizeof(GPIO_InitStruct));
  GPIO_InitStruct.Pin = BUTTON_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = BUTTON_STATE_ACTIVE ? GPIO_PULLDOWN : GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(BUTTON_PORT, &GPIO_InitStruct);

// #ifdef UART_ID
  // UARTn_CLK_ENABLE();

  // // UART
  // memset(&GPIO_InitStruct, 0, sizeof(GPIO_InitStruct));
  // GPIO_InitStruct.Pin       = UART_TX_PIN | UART_RX_PIN;
  // GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
  // GPIO_InitStruct.Pull      = GPIO_PULLUP;
  // GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_HIGH;
  // GPIO_InitStruct.Alternate = UART_GPIO_AF;
  // HAL_GPIO_Init(UART_GPIO_PORT, &GPIO_InitStruct);

  // UartHandle = (UART_HandleTypeDef){
    // .Instance        = USARTn,
    // .Init.BaudRate   = CFG_BOARD_UART_BAUDRATE,
    // .Init.WordLength = UART_WORDLENGTH_8B,
    // .Init.StopBits   = UART_STOPBITS_1,
    // .Init.Parity     = UART_PARITY_NONE,
    // .Init.HwFlowCtl  = UART_HWCONTROL_NONE,
    // .Init.Mode       = UART_MODE_TX_RX,
    // .Init.OverSampling = UART_OVERSAMPLING_16
  // };
  // HAL_UART_Init(&UartHandle);
  // HAL_UARTEx_EnableFifoMode(&UartHandle);
// #endif

  // USB Pins TODO double check USB clock and pin setup
  // Configure USB DM and DP pins. This is optional, and maintained only for user guidance.
  memset(&GPIO_InitStruct, 0, sizeof(GPIO_InitStruct));
  GPIO_InitStruct.Pin = (GPIO_PIN_11 | GPIO_PIN_12);
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  __HAL_RCC_USB_CLK_ENABLE();

  board_vbus_sense_init();

#if 1
  // USB PD
  // Default CC1/CC2 is PB4/PB6

  // Enable pwr for disabling dead battery feature in Power's CR3
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_RCC_CRC_CLK_ENABLE();
  __HAL_RCC_UCPD1_CLK_ENABLE();

  // Enable DMA for USB PD
  __HAL_RCC_DMAMUX1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();
#endif

  // GPIO_Output_Init();
  // DAC1_CH1_Triangle_Init();

}

void board_system_reset(void){
    HAL_NVIC_SystemReset();
}


#define SYSTEM_BOOTLOADER_ADDR   0x1FFF0000

void board_reset_to_bootloader(void) {
    // 1. Globally disable interrupts while we mess with context
    __disable_irq();

    // 2. Shut down your USB stack cleanly if using TinyUSB
    #if CFG_TUD_ENABLED
    tud_deinit(0);
    #endif

    // 3. Reset the STM32 RCC Clocks back to default 16MHz HSI state
    HAL_RCC_DeInit();

    // 4. Disable SysTick completely (ARM Cortex-M Syntax)
    SysTick->CTRL = 0;
    SysTick->LOAD = 0;
    SysTick->VAL  = 0;

    // 5. Clear all active peripheral interrupt channels
    for (uint8_t i = 0; i < 8; i++) {
        NVIC->ICER[i] = 0xFFFFFFFF;
        NVIC->ICPR[i] = 0xFFFFFFFF;
    }

    // 6. Re-enable interrupts right before jumping 
    // (The system bootloader relies on interrupts to run USB DFU)
    __enable_irq();

    // 7. ARM MANDATORY: Fetch and assign the Main Stack Pointer (MSP)
    __set_MSP(*(__IO uint32_t*)SYSTEM_BOOTLOADER_ADDR);

    // 8. Fetch the bootloader reset handler address (Base + 4 bytes)
    
    //   void (*bootloader_entry)(void) = (void (*)(void))0x1FFF8000;
//
//   bootloader_entry();
    
    uint32_t jump_address = *(__IO uint32_t*)(SYSTEM_BOOTLOADER_ADDR + 4);

    // 9. Execute the inline function pointer call to jump
    ((void (*)(void))jump_address)();

    // Catch loop just in case
    while(1);
}

//--------------------------------------------------------------------+
// Board porting API
//--------------------------------------------------------------------+

void board_led_write(bool state) {
  GPIO_PinState pin_state = (GPIO_PinState)(state ? LED_STATE_ON : (1 - LED_STATE_ON));
  HAL_GPIO_WritePin(LED_PORT, LED_PIN, pin_state);
}

uint32_t board_button_read(void) {
  return BUTTON_STATE_ACTIVE == HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN);
}

void board_set_select_01(void){
   
   LL_GPIO_SetOutputPin(GPIOB, LL_GPIO_PIN_7); //Select Hall (not VREF)
}



size_t board_get_unique_id(uint8_t id[], size_t max_len) {
  (void) max_len;
  volatile uint32_t * stm32_uuid = (volatile uint32_t *) UID_BASE;
  uint32_t* id32 = (uint32_t*) (uintptr_t) id;
  uint8_t const len = 12;

  id32[0] = stm32_uuid[0];
  id32[1] = stm32_uuid[1];
  id32[2] = stm32_uuid[2];

  return len;
}

int board_uart_read(uint8_t *buf, int len) {
#ifdef UART_ID
  int count = 0;
  while (count < len) {
    if (__HAL_UART_GET_FLAG(&UartHandle, UART_FLAG_RXNE)) {
      buf[count] = (uint8_t) UartHandle.Instance->RDR;
      count++;
    } else {
      break;
    }
  }
  return count;
#else
  (void) buf; (void) len;
  return 0;
#endif
}

int board_uart_write(void const *buf, int len) {
#ifdef UART_ID
  const uint8_t *p = (const uint8_t *) buf;
  int count = 0;
  while (count < len) {
    if (__HAL_UART_GET_FLAG(&UartHandle, UART_FLAG_TXE)) {
      UartHandle.Instance->TDR = p[count];
      count++;
    } else {
      break;
    }
  }
  return count;
#else
  (void) buf; (void) len;
  return -1;
#endif
}

// #ifdef DAC_ENABLE
// void DAC_set_values(uint16_t ch1, uint16_t ch2)
// {
    // /* 12-bit right-aligned data */
    // if (ch1&0x8000){
        // LL_DAC_ConvertData12RightAligned(DAC1, LL_DAC_CHANNEL_1, ch1&0x0FFF);
        // LL_DAC_TrigSWConversion(DAC1, LL_DAC_CHANNEL_1);
    // }
    
    // if (ch2&0x8000){
        // LL_DAC_ConvertData12RightAligned(DAC1, LL_DAC_CHANNEL_2, ch2&0x0FFF);
        // LL_DAC_TrigSWConversion(DAC1, LL_DAC_CHANNEL_2);
    // }
// }
// #endif


// void select_signal_gain_ch1(uint8_t signal, uint8_t gain){
    
    // uint32_t odr = READ_REG(GPIOx->ODR) ;
    // WRITE_REG(GPIOx->BSRR, ((odr & PinMask) << 16u) | (~odr & PinMask));

    // //signal
    // //PB4 = 00
    // //PGA_ch
    // //PB6 = 01

// }






    //LL_SPI_TransmitData8(SPI_TypeDef *SPIx, uint8_t TxData)

uint16_t ch1_offset_table[] = {2045, 2059, 2045, 2071, 2045, 2045, 2045, 2045};

// void select_signal_gain_ch1(uint16_t signal, uint16_t gain){
    
    // static uint8_t pga_config = 0;
    // bool spi_update = 0;
    
    // if (signal & 0x8000){
        // spi_update = 1;
        // //      B2    B1    B0  signal
        // //     PGA   PGA S00=S01    
        // //     CAL   CHx  B6=B4  
        // //      0     0     0   V_3V3           [2045]         
        // //      0     0     1   V_HALL FRONT    [2059] //default
        // //      0     1     0   V_EXT           [2045]
        // //      0     1     1   V_HALL SIDE     [2071]
        // //      1     0     0   CAL1            [2045]
        // //      1     0     1   CAL2            [2045]
        // //      1     1     0   CAL3            [2045]
        // //      1     1     1   CAL4            [2045]
        
        // uint8_t pga_ch_mask = 0x0F;
        // pga_config &= ~pga_ch_mask;   
        
        // if (!(signal & 0x4)){
            // uint16_t signal_gpio_bit = (signal & 0x1);
            // uint16_t signal_gpio = signal_gpio_bit << 6 | signal_gpio_bit << 4;
            // uint16_t signal_mask = 1 << 6 | 1 << 4;     
            // WRITE_REG(GPIOB->BSRR, (((~signal_gpio)&signal_mask) << 16) | (signal_gpio & signal_mask));
            
            // pga_config |= (signal & 0x2) >> 1;
        // }
        // else {
            // pga_config |= 0x0C | (signal & 0x3);
        // }
        
        // DAC_set_values(0x8000 | ch1_offset_table[(signal&0x7)], 0x0000);
        
    // }
    
    // if (gain & 0x8000){
        // spi_update = 1;

        // //      B2    B1    B0   gain
        // //      0     0     0      1x
        // //      0     0     1      2x
        // //      0     1     0      5x
        // //      0     1     1     10x
        // //      1     0     0     20x
        // //      1     0     1     50x
        // //      1     1     0    100x
        // //      1     1     1    200x //default

        // uint8_t pga_gain_mask = 0xF0;
        // pga_config &= ~pga_gain_mask;
        // pga_config |= (gain & 0x7) << 4;    

        // if (gain&0x00F0){
            
            // //uint32_t gain_arg = (((gain&0x00F0)>>4)-1) << OPAMP_CSR_PGGAIN_Pos;
            // uint32_t gain_arg = LL_OPAMP_PGA_GAIN_2_OR_MINUS_1;
            // switch ((gain & 0x0070) >> 4)
            // {
                // case 1: gain_arg = LL_OPAMP_PGA_GAIN_2_OR_MINUS_1; break;
                // case 2: gain_arg = LL_OPAMP_PGA_GAIN_4_OR_MINUS_3; break;
                // case 3: gain_arg = LL_OPAMP_PGA_GAIN_8_OR_MINUS_7; break;
                // case 4: gain_arg = LL_OPAMP_PGA_GAIN_16_OR_MINUS_15; break;
                // case 5: gain_arg = LL_OPAMP_PGA_GAIN_32_OR_MINUS_31; break;
                // case 6: gain_arg = LL_OPAMP_PGA_GAIN_64_OR_MINUS_63; break;
            // }
            // LL_OPAMP_Disable(OPAMP1);
            // LL_OPAMP_SetFunctionalMode(OPAMP1, LL_OPAMP_MODE_PGA_IO0_BIAS);
            // LL_OPAMP_SetPGAGain(OPAMP1, gain_arg);
            // OPAMP1->CSR &= ~OPAMP_CSR_CALON;
            // LL_OPAMP_Enable(OPAMP1);
        // }
        // else {
            // LL_OPAMP_Disable(OPAMP1);
            // LL_OPAMP_SetFunctionalMode(OPAMP1, LL_OPAMP_MODE_FOLLOWER);
            // LL_OPAMP_Enable(OPAMP1);
        // }


        
    // }
    
    // if (spi_update){
        // LL_GPIO_ResetOutputPin(GPIOA, SPI1_NSS_PIN);
        // LL_SPI_TransmitData8(SPI1, 0x2A);
        // LL_SPI_TransmitData8(SPI1, pga_config);
        // while (LL_SPI_IsActiveFlag_BSY(SPI1)) __NOP();
        // LL_GPIO_SetOutputPin(GPIOA, SPI1_NSS_PIN);
    // }
// }

// uint16_t ch2_offset_table[] = {2044, 2060, 2044, 2039};

// void select_signal_gain_ch2(uint16_t signal, uint16_t gain){
    // if (signal & 0x8000){
        // uint16_t signal_mask  =    0x3 << 7;
        // uint16_t signal_input = signal << 7;

        // //    S00 S01    
        // //    B8  B7
        // //    0    0  V_EXT             [2044]
        // //    0    1  V_HALL FRONT      [2060] //default
        // //    1    0  V_EXT             [2044]
        // //    1    1  V_HALL SIDE       [2039]

        // WRITE_REG(GPIOB->BSRR, (((~signal_input)&signal_mask) << 16) | (signal_input & signal_mask));
        // DAC_set_values(0x0000, 0x8000 | ch2_offset_table[(signal&0x3)]);
    // }
    
    // if (gain & 0x8000){
        // uint16_t gain_mask  =  0x3 << 8;
        // uint16_t gain_input = gain << 8;
        
        // //    S10 S11    
        // //    A9  A8
        // //    0    0  20 x 2 =  40x
        // //    0    1  20 x 5 = 100x
        // //    1    0 100 x 2 = 200x //default
        // //    1    1 100 x 5 = 500x
            
        // WRITE_REG(GPIOA->BSRR, (((~gain_input)&gain_mask) << 16) | (gain_input & gain_mask));
    
        // if (gain&0x00F0){
            
            // //uint32_t gain_arg = (((gain&0x0070)>>4)-1) << OPAMP_CSR_PGGAIN_Pos;
            // uint32_t gain_arg = LL_OPAMP_PGA_GAIN_2_OR_MINUS_1;
            // switch ((gain & 0x0070) >> 4)
            // {
                // case 1: gain_arg = LL_OPAMP_PGA_GAIN_2_OR_MINUS_1; break;
                // case 2: gain_arg = LL_OPAMP_PGA_GAIN_4_OR_MINUS_3; break;
                // case 3: gain_arg = LL_OPAMP_PGA_GAIN_8_OR_MINUS_7; break;
                // case 4: gain_arg = LL_OPAMP_PGA_GAIN_16_OR_MINUS_15; break;
                // case 5: gain_arg = LL_OPAMP_PGA_GAIN_32_OR_MINUS_31; break;
                // case 6: gain_arg = LL_OPAMP_PGA_GAIN_64_OR_MINUS_63; break;
            // }
            
            // LL_OPAMP_Disable(OPAMP2);
            // LL_OPAMP_SetFunctionalMode(OPAMP2, LL_OPAMP_MODE_PGA_IO0_BIAS);
            // LL_OPAMP_SetPGAGain(OPAMP2, gain_arg);
            // OPAMP1->CSR &= ~OPAMP_CSR_CALON;
            // LL_OPAMP_Enable(OPAMP2);

        // }
        // else {
            // LL_OPAMP_Disable(OPAMP2);
            // LL_OPAMP_SetFunctionalMode(OPAMP2, LL_OPAMP_MODE_FOLLOWER);
            // LL_OPAMP_Enable(OPAMP2);
        // }
    
    // }
// }


void board_init_DMA(uint8_t* buf, size_t buf_len){

 //ENABLE DMA
    
    //STM32G431 32kB is category 2 device
    //DMAMUX channels 0 to  5 are connected to DMA1 channels 1 to 6
    //DMAMUX channels 6 to 11 are connected to DMA2 channels 1 to 6
    
    bsp_adc* active_adc = &test_pipeline.adc;

    
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_DMA1);
    LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_DMAMUX1);
    
    LL_DMA_InitTypeDef dma_init_struct = {0};
    
    uint32_t dma_req = get_dma_req(active_adc->adc);
    
    dma_init_struct.PeriphOrM2MSrcAddress   = (uint32_t)&(active_adc->adc->DR);
    dma_init_struct.MemoryOrM2MDstAddress   = (uint32_t)buf;
    dma_init_struct.Direction               = LL_DMA_DIRECTION_PERIPH_TO_MEMORY;
    dma_init_struct.Mode                    = LL_DMA_MODE_CIRCULAR;
    dma_init_struct.PeriphOrM2MSrcIncMode   = LL_DMA_PERIPH_NOINCREMENT;
    dma_init_struct.MemoryOrM2MDstIncMode   = LL_DMA_MEMORY_INCREMENT;
    dma_init_struct.PeriphOrM2MSrcDataSize  = LL_DMA_PDATAALIGN_HALFWORD;
    dma_init_struct.MemoryOrM2MDstDataSize  = LL_DMA_MDATAALIGN_HALFWORD;
    dma_init_struct.NbData                  = buf_len;
    dma_init_struct.PeriphRequest           = dma_req;
    dma_init_struct.Priority                = LL_DMA_PRIORITY_HIGH;

    LL_DMA_DisableChannel(DMA1, LL_DMA_CHANNEL_1);
    
    LL_DMA_Init(DMA1, LL_DMA_CHANNEL_1, &dma_init_struct);
    LL_DMAMUX_SetRequestID(DMAMUX1, LL_DMAMUX_CHANNEL_0, dma_req); //LL_DMAMUX_REQ_TIM2_UP

    LL_DMA_EnableIT_TC(DMA1, LL_DMA_CHANNEL_1); //transfer complete
    LL_DMA_EnableIT_HT(DMA1, LL_DMA_CHANNEL_1); //half transfer

    NVIC_SetPriority(DMA1_Channel1_IRQn, NVIC_EncodePriority(NVIC_GetPriorityGrouping(), 0, 0));
    NVIC_EnableIRQ(DMA1_Channel1_IRQn);

    LL_DMA_EnableChannel(DMA1, LL_DMA_CHANNEL_1);

}



bsp_adc* active_adc;
void board_activate_ADC(void)
{
    
    active_adc = &test_pipeline.adc;
    init_ADC_clock(active_adc->adc);

    //Disable deep power down and enable regulator
    LL_ADC_DisableDeepPowerDown(active_adc->adc); // 1. Exit Deep-power-down mode by clearing DEEPPWD bit.   
    LL_ADC_EnableInternalRegulator(active_adc->adc); // 2. Enable the ADC voltage regulator by setting ADVREGEN.
    for(volatile uint32_t i = 0; i < (20 * SystemCoreClock / 1000 / 1000); i++); //20 us wait
    
    //Calibrate ADC
    board_led_write(1);
    LL_ADC_StartCalibration(active_adc->adc, LL_ADC_SINGLE_ENDED);
    while (LL_ADC_IsCalibrationOnGoing(active_adc->adc)); // Wait for calibration to finish
    board_led_write(0);
    for(volatile uint32_t i = 0; i < 100; i++); // Delay post-calibration (~4 ADC clock cycles)

    init_ADC_config(active_adc);

    LL_ADC_Enable(active_adc->adc);

    
}

void board_start_acquisition(void){
  
  //LL_TIM_SetCounter(TIM3, 0);
  //LL_TIM_EnableCounter(TIM2); 
  LL_ADC_REG_StartConversion(active_adc->adc); 
  board_led_write(1);
}

void board_stop_acquisition(void){
  
  //LL_TIM_DisableCounter(TIM2);
  LL_ADC_REG_StopConversion(active_adc->adc); 
  board_led_write(0);
}



// void board_write_SPI(uint8_t* buf, size_t buf_size){
        // LL_GPIO_ResetOutputPin(GPIOA, SPI1_NSS_PIN);
        // for (size_t i=0; i < buf_size; i++){
            // LL_SPI_TransmitData8(SPI1, buf[i]);
        // }
        // while (LL_SPI_IsActiveFlag_BSY(SPI1)) __NOP();
        // LL_GPIO_SetOutputPin(GPIOA, SPI1_NSS_PIN);
// }



#if CFG_TUSB_OS == OPT_OS_NONE
volatile uint32_t system_ticks = 0;

void SysTick_Handler(void) {
  HAL_IncTick();
  system_ticks++;
}

uint32_t tusb_time_millis_api(void) {
  return system_ticks;
}
#endif

void HardFault_Handler(void) {
  __asm("BKPT #0\n");
}

// Required by __libc_init_array in startup code if we are compiling using
// -nostdlib/-nostartfiles.
void _init(void) {
}

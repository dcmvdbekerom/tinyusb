



static void enable_tim_clk(TIM_TypeDef * TIMx) {
    if (TIMx == TIM2)       LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM2);
    else if (TIMx == TIM3)  LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM3);
    else if (TIMx == TIM4)  LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM4);
#ifdef TIM5    
    else if (TIMx == TIM5)  LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM5);
#endif
    else if (TIMx == TIM6)  LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM6);
    else if (TIMx == TIM7)  LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM7);
    else if (TIMx == TIM1)  LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_TIM1);
    else if (TIMx == TIM8)  LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_TIM8);
    else if (TIMx == TIM15) LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_TIM15);
    else if (TIMx == TIM16) LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_TIM16);
    else if (TIMx == TIM17) LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_TIM17);
#ifdef TIM20
    else if (TIMx == TIM20) LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_TIM20);
#endif
}


static void enable_dac_clk(DAC_TypeDef * DACx){
    LL_AHB2_GRP1_EnableClock(0x1UL << (16U + (((uint32_t)DACx - (uint32_t)DAC1) >> 10)));
}



static void enable_gpio_clk(GPIO_TypeDef * GPIOx){
    LL_AHB2_GRP1_EnableClock(0x1UL << (((uint32_t)GPIOx - (uint32_t)GPIOA) >> 10));
}
    
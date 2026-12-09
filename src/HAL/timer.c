
#include "timer.h"

extern uint32_t SystemCoreClock;

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
void mainTimerInit(void)
{
	/* USER CODE BEGIN TIM2_Init 0 */

	/* USER CODE END TIM2_Init 0 */

	LL_TIM_InitTypeDef TIM_InitStruct = {0};

	/* Peripheral clock enable */
	LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM4);
	
	NVIC_SetPriority(TIM4_IRQn, NVIC_EncodePriority(NVIC_GetPriorityGrouping(), 3, 0));
	NVIC_EnableIRQ(TIM4_IRQn);
	
	TIM_InitStruct.Prescaler = 0;
	TIM_InitStruct.CounterMode = LL_TIM_COUNTERMODE_UP;
	TIM_InitStruct.Autoreload = 382164;
	TIM_InitStruct.ClockDivision = LL_TIM_CLOCKDIVISION_DIV1;
	LL_TIM_Init(TIM4, &TIM_InitStruct);
	LL_TIM_EnableARRPreload(TIM4);
	LL_TIM_SetClockSource(TIM4, LL_TIM_CLOCKSOURCE_INTERNAL);
	LL_TIM_SetTriggerOutput(TIM4, LL_TIM_TRGO_RESET);
	LL_TIM_DisableMasterSlaveMode(TIM4);

	LL_TIM_ClearFlag_UPDATE(TIM4);
	LL_TIM_EnableIT_UPDATE(TIM4);
	mainTimerStart();
}

void mainTimerPause()
{
	TIM4->CR1 &= ~0x0001;
}

void mainTimerStart()
{
	TIM4->CNT = 0;
	TIM4->CR1 |= 0x0001;
}

void mainTimerSetFrequency(uint32_t hz)
{
	if (hz == 0)
	{
		return;
	}

	uint32_t arr = SystemCoreClock / hz;
	if (arr < 2)
	{
		arr = 2;
	}

	LL_TIM_SetAutoReload(TIM4, arr - 1);
	LL_TIM_GenerateEvent_UPDATE(TIM4);
}

/**
  * @brief This function handles TIM2 global interrupt.
  * ATTENTION: uncommented this IRQ handler in hardwarepackage, in "HardwareTimer.cpp"
  */
void TIM4_IRQHandler(void)
{
	callbacks._mainTimerCallback();
	LL_TIM_ClearFlag_UPDATE(TIM4);
}

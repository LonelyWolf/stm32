// Delay functions using SysTick timer
// Minimal delay length is 1ms
// note: SysTick counts only during Delay_ms() and raises no interrupts


#include "delay.h"


// Initialize delay (configure SysTick counter)
// note: must be called each time when the system core clock has been changed
void Delay_Init(void) {
	// Stop the counter, Delay_ms() starts it
	SysTick->CTRL = 0UL;

	// Set reload register to count every millisecond
	SysTick->LOAD = (uint32_t)((SystemCoreClock / 1000UL) - 1UL);
}

// Do a delay for a specified number of milliseconds
// input:
//   ms - number of milliseconds to wait
// note: the delay is not shorter than requested and at most one clock longer
// note: not reentrant, don't call it from interrupt handlers: one that interrupted a delay would stop
//       the counter at its end, and the interrupted delay would never end
void Delay_ms(uint32_t ms) {
	// Writing VAL clears the counter and COUNTFLAG, a flag left from an earlier wrap would shorten the delay
	SysTick->VAL = 0UL;
	SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;

	while (ms) {
		// COUNTFLAG is cleared by this read
		if (SysTick->CTRL & SysTick_CTRL_COUNTFLAG_Msk) {
			ms--;
		}
	}

	SysTick->CTRL = 0UL;
}

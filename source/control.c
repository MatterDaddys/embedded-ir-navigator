#include <control.h>

static volatile uint32_t millis = 0U;

void SysTick_Handler(void)
{
    millis++;
}

void sleep(uint32_t milliseconds)
{
    uint32_t start_millis = millis;

    while ((millis - start_millis) < milliseconds)
    {
    }
}




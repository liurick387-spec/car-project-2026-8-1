#include "led.h"


void LED_ON(void)
{
	DL_GPIO_clearPins(LED_PORT,LED_led_PIN);
}

void LED_OFF(void)
{
	DL_GPIO_setPins(LED_PORT,LED_led_PIN);
}

void LED_Toggle(void)
{
	DL_GPIO_togglePins(LED_PORT,LED_led_PIN);
}

void LED_Flash(uint16_t time)
{
	static uint16_t temp;
	if(time==0) LED_ON();
	else if(++temp==time) LED_Toggle(),temp=0;
}

/*
 * J5外接LED：PA8 -> 限流电阻 -> LED正极，LED负极 -> GND。
 * 与板载PB9 LED完全独立，不改变原有500ms心跳灯逻辑。
 */
void EXT_LED_ON(void)
{
    DL_GPIO_setPins(EXT_LED_PORT, EXT_LED_led_PIN);
}

void EXT_LED_OFF(void)
{
    DL_GPIO_clearPins(EXT_LED_PORT, EXT_LED_led_PIN);
}

void EXT_LED_Toggle(void)
{
    DL_GPIO_togglePins(EXT_LED_PORT, EXT_LED_led_PIN);
}


/*
 * LED.c - LED 제어
 */
#include <avr/io.h>
#include <avr/interrupt.h>
#include "LED.h"
#include "StepMotor.h"   /* delay_ms() */

#define LED_MASK  ((uint8_t)(0x0F << LED_SHIFT))

static volatile uint8_t led_state;     /* 켜진 LED 마스크, bit0 = LED1 */

/* 포트에 반영한다. PF0~PF3 은 센서 ADC 입력이라 건드리지 않는다 */
static void led_apply(uint8_t mask)
{
	uint8_t bits = (uint8_t)((mask & 0x0F) << LED_SHIFT);
	uint8_t s = SREG;
	cli();
#if LED_ACTIVE_LOW
	LED_PORT = (uint8_t)((LED_PORT | LED_MASK) & (uint8_t)~bits);
#else
	LED_PORT = (uint8_t)((LED_PORT & (uint8_t)~LED_MASK) | bits);
#endif
	SREG = s;
}

void led_init(void)
{
	LED_DDR |= LED_MASK;
	led_write(0);
}

void led_write(uint8_t mask)
{
	led_state = mask & 0x0F;
	led_apply(led_state);
}

void led_blink(uint8_t mask, uint8_t times, uint16_t on_ms, uint16_t off_ms)
{
	for (uint8_t i = 0; i < times; i++) {
		led_write(mask);
		delay_ms(on_ms);
		led_write(0);
		delay_ms(off_ms);
	}
}

/* ---- 교재 호환 함수 ---- */
void InitializeLED(void) { led_init(); }
void LED_ON(int nLED)    { led_write(led_state | (uint8_t)(((uint8_t)nLED >> LED_SHIFT) & 0x0F)); }
void LED_OFF(int nLED)   { led_write(led_state & (uint8_t)~(((uint8_t)nLED >> LED_SHIFT) & 0x0F)); }

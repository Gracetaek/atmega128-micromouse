/*
 * switch.c - 스위치 디바운스와 눌림 이벤트
 */
#include <avr/io.h>
#include <avr/interrupt.h>
#include "switch.h"

static const uint8_t sw_bit[2] = {SW1_BIT, SW2_BIT};
static volatile uint8_t sw_stable[2];    /* 디바운스로 확정된 상태, 1 = 눌림 */
static volatile uint8_t sw_cnt[2];
static volatile uint8_t sw_event;        /* bit0 = BTN1, bit1 = BTN2 눌림 이벤트 */

void sw_init(void)
{
	SW_DDR &= (uint8_t)~((1 << SW1_BIT) | (1 << SW2_BIT));      /* 입력 */
#if SW_INTERNAL_PULLUP
	SW_PORT |= (1 << SW1_BIT) | (1 << SW2_BIT);                   /* 내부 풀업 */
#endif
	sw_stable[0] = sw_stable[1] = 0;
	sw_cnt[0] = sw_cnt[1] = 0;
	sw_event = 0;
}

uint8_t btn_down(uint8_t b)
{
	return (SW_PIN & (1 << sw_bit[b])) ? 0 : 1;
}

uint8_t btn_pressed(uint8_t b)
{
	uint8_t m = (uint8_t)(1 << b), r;
	uint8_t s = SREG;
	cli();
	r = (sw_event & m) ? 1 : 0;
	sw_event &= (uint8_t)~m;
	SREG = s;
	return r;
}

/* 1ms 마다 호출된다. 핀 값이 DEBOUNCE_MS 동안 계속 바뀐 값이면 상태를 확정하고,
 * 눌림으로 확정되는 순간 이벤트를 남긴다. */
void sw_tick_1ms(void)
{
	for (uint8_t i = 0; i < 2; i++) {
		uint8_t raw = btn_down(i);
		if (raw == sw_stable[i]) {
			sw_cnt[i] = 0;
		} else if (++sw_cnt[i] >= DEBOUNCE_MS) {
			sw_stable[i] = raw;
			sw_cnt[i] = 0;
			if (raw) sw_event |= (uint8_t)(1 << i);
		}
	}
}

/* ---- 교재 호환 함수 ---- */
void InitializeSwitch(void) { sw_init(); }
char SW1(void) { return (char)btn_pressed(BTN1); }
char SW2(void) { return (char)btn_pressed(BTN2); }

/*
 * switch.h - 스위치 입력. SW1 = PD0, SW2 = PD1, 누르면 LOW
 *
 *  btn_pressed(BTN1) : 한 번 누를 때마다 정확히 한 번 1 을 돌려준다
 *  btn_down(BTN1)    : 지금 눌려 있으면 1. 디바운스 없이 핀 값을 바로 읽는다
 *  디바운스는 Timer0 1ms 인터럽트에서 sw_tick_1ms() 로 처리한다.
 */
#ifndef SWITCH_H_
#define SWITCH_H_

#include <stdint.h>

#ifndef TRUE
#define TRUE  1
#endif
#ifndef FALSE
#define FALSE 0
#endif

#define SW_DDR          DDRD
#define SW_PORT         PORTD
#define SW_PIN          PIND
#define SW1_BIT         PD0
#define SW2_BIT         PD1
#define SW_INTERNAL_PULLUP 1    /* 내부 풀업 사용 */
#define DEBOUNCE_MS     20      /* 이 시간 동안 같은 값이 유지되면 눌림으로 확정 */

#define BTN1  0
#define BTN2  1

void    sw_init(void);
uint8_t btn_pressed(uint8_t b);      /* 눌림 이벤트. 한 번 읽으면 지워진다 */
uint8_t btn_down(uint8_t b);         /* 현재 눌림 상태 */
void    sw_tick_1ms(void);           /* Timer0 ISR 전용 */

/* ---- 교재 호환 함수 ---- */
void InitializeSwitch(void);
char SW1(void);                      /* 눌렸으면 한 번만 TRUE */
char SW2(void);

#endif /* SWITCH_H_ */

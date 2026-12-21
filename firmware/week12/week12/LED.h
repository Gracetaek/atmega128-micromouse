/*
 * LED.h - LED 4개. PF4~PF7, LOW 일 때 켜짐
 *
 *  led_write(0x05) 처럼 마스크로 켠다. bit0 = LED1 ... bit3 = LED4
 *  교재 호환 함수 LED_ON(LED1) 은 포트 비트값 0x10~0x80 을 받는다.
 */
#ifndef LED_H_
#define LED_H_

#include <stdint.h>

#ifndef TRUE
#define TRUE  1
#endif
#ifndef FALSE
#define FALSE 0
#endif

#define LED_DDR         DDRF
#define LED_PORT        PORTF
#define LED_SHIFT       4       /* LED1 = PF4 */
#define LED_ACTIVE_LOW  1       /* 1 이면 0 을 써야 켜진다 */

void led_init(void);
void led_write(uint8_t mask);       /* 하위 4비트를 그대로 표시, 1 = 켜짐 */
/* mask 의 LED 들을 on_ms 켜고 off_ms 끄기를 times 번 반복한다 */
void led_blink(uint8_t mask, uint8_t times, uint16_t on_ms, uint16_t off_ms);

/* ---- 교재 호환 함수 ---- */
#define LED1 0x10
#define LED2 0x20
#define LED3 0x40
#define LED4 0x80
void InitializeLED(void);
void LED_ON(int nLED);
void LED_OFF(int nLED);

#endif /* LED_H_ */

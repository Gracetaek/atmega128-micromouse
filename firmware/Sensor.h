/*
 * Sensor.h - 적외선 벽 센서와 UART1
 *
 *  센서     발광      수광
 *  전방     PB6       PF2, ADC2
 *  좌측     PB6       PF1, ADC1
 *  우측     PB5       PF0, ADC0
 *
 *  PB7 쪽 기판에 문제가 있어 전방과 좌측 발광 소자를 PB6 하나로 함께 구동한다.
 */
#ifndef SENSOR_H_
#define SENSOR_H_

#include <stdint.h>

#ifndef TRUE
#define TRUE  1
#endif
#ifndef FALSE
#define FALSE 0
#endif

#define FRONT_SENSOR  0
#define LEFT_SENSOR   1
#define RIGHT_SENSOR  2

#define ADC_VREF_TYPE 0x40    /* AVCC 5V 기준 */

/* 1 이면 "발광 ON 값 - 발광 OFF 값" 으로 주변광을 뺀다. 0 이면 ON 값만 쓴다. */
#define SENSOR_USE_DIFF 1

/* readSensor() 결과에 곱하는 배율. 값을 키우면 벽 거리 차이가 크게 보여서
 * 중앙 보정이 더 민감해진다. 이 값을 바꾸면 모드3 기준값을 다시 측정하고
 * 아래 WALL_TH_* 도 다시 맞춰야 한다. */
#define SENSOR_GAIN     3

/* 모드2 센서 확인용 고정 임계값. 측정값이 이보다 크면 벽으로 표시한다.
 * 주행 판단은 이 값이 아니라 모드3에서 측정한 기준값을 쓴다. */
#define WALL_TH_FRONT   30
#define WALL_TH_LEFT    30
#define WALL_TH_RIGHT   30

void         InitializeSensor(void);
unsigned int read_adc(uint8_t adc_input);
unsigned int readSensor(uint8_t si);   /* si = FRONT_SENSOR, LEFT_SENSOR, RIGHT_SENSOR */

/* UART1 : 9600bps, 8N1, 송신만 사용 */
void UART1_Init(void);
void UART1_Transmit(char data);

#endif /* SENSOR_H_ */

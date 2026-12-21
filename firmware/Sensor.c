/*
 * Sensor.c - 적외선 벽 센서 읽기와 UART1 송신
 */
#define F_CPU 16000000UL
#include <avr/io.h>
#include <util/delay.h>
#include "Sensor.h"

void InitializeSensor(void)
{
	/* 발광 핀 PB5, PB6 출력, 처음에는 끔 */
	DDRB |= (1 << 5) | (1 << 6);
	PORTB &= ~((1 << 5) | (1 << 6));

	/* 수광 핀 PF0~PF2 입력, 풀업 없음 */
	DDRF &= ~((1 << 0) | (1 << 1) | (1 << 2));
	PORTF &= ~((1 << 0) | (1 << 1) | (1 << 2));

	/* ADC : AVCC 기준, 분주 128 -> 125kHz */
	ADMUX = ADC_VREF_TYPE;
	ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
}

/* adc_input 채널 0~7 = PF0~PF7 을 한 번 변환한다 */
unsigned int read_adc(uint8_t adc_input)
{
	ADMUX = adc_input | ADC_VREF_TYPE;
	_delay_us(10);                      /* 채널 전환 후 안정화 */
	ADCSRA |= (1 << ADSC);
	while (!(ADCSRA & (1 << ADIF)));
	ADCSRA |= (1 << ADIF);
	return ADCW;
}

/* 센서 하나를 읽는다. SENSOR_USE_DIFF 가 1 이면 발광을 켜기 전 값을 먼저 읽어
 * 주변광만큼 빼고, 결과에 SENSOR_GAIN 을 곱한다. 발광 후 50us 를 기다리는 것은
 * 수광 회로의 고역통과 필터를 신호가 통과할 시간이다. */
unsigned int readSensor(uint8_t si)
{
	unsigned int ret = 0;
#if SENSOR_USE_DIFF
	int off, on, diff;
#endif
	switch (si)
	{
		case FRONT_SENSOR:               /* 발광 PB6, 수광 ADC2 */
#if SENSOR_USE_DIFF
		off = (int)read_adc(2);
#endif
		PORTB |= (1 << 6);
		_delay_us(50);
#if SENSOR_USE_DIFF
		on = (int)read_adc(2);
		PORTB &= ~(1 << 6);
		diff = on - off;
		ret = (unsigned int)(diff > 0 ? diff : 0) * SENSOR_GAIN;
#else
		ret = read_adc(2) * SENSOR_GAIN;
		PORTB &= ~(1 << 6);
#endif
		break;

		case LEFT_SENSOR:                /* 발광 PB6, 수광 ADC1 */
#if SENSOR_USE_DIFF
		off = (int)read_adc(1);
#endif
		PORTB |= (1 << 6);
		_delay_us(50);
#if SENSOR_USE_DIFF
		on = (int)read_adc(1);
		PORTB &= ~(1 << 6);
		diff = on - off;
		ret = (unsigned int)(diff > 0 ? diff : 0) * SENSOR_GAIN;
#else
		ret = read_adc(1) * SENSOR_GAIN;
		PORTB &= ~(1 << 6);
#endif
		break;

		case RIGHT_SENSOR:               /* 발광 PB5, 수광 ADC0 */
#if SENSOR_USE_DIFF
		off = (int)read_adc(0);
#endif
		PORTB |= (1 << 5);
		_delay_us(50);
#if SENSOR_USE_DIFF
		on = (int)read_adc(0);
		PORTB &= ~(1 << 5);
		diff = on - off;
		ret = (unsigned int)(diff > 0 ? diff : 0) * SENSOR_GAIN;
#else
		ret = read_adc(0) * SENSOR_GAIN;
		PORTB &= ~(1 << 5);
#endif
		break;
	}
	return ret;
}

/* ---- UART1 : 9600bps 8N1, 송신만 ---- */
void UART1_Init(void)
{
	UBRR1H = 0;
	UBRR1L = 103;                            /* 16MHz 에서 9600bps */
	UCSR1B = (1 << TXEN1);
	UCSR1C = (1 << UCSZ11) | (1 << UCSZ10);  /* 8비트, 패리티 없음, 정지 1비트 */
}

void UART1_Transmit(char data)
{
	while (!(UCSR1A & (1 << UDRE1)));
	UDR1 = data;
}

/*
 * StepMotor.c - 스텝 모터 구동과 보드 공통 타이밍
 *
 *  Timer1 오버플로 -> 왼쪽 모터 1스텝, PORTD 상위 4비트
 *  Timer3 오버플로 -> 오른쪽 모터 1스텝, PORTE 상위 4비트
 *  분주비 256 이라 1카운트 = 16us 다. 다음 스텝까지의 간격이 iv 카운트이면
 *  TCNT 에 65536 - iv 를 더해 다음 오버플로 시점을 정한다.
 *
 *  Timer0 : CTC, 16MHz / 64 / 250 = 1kHz. 1ms 마다 시계를 올리고
 *  motor_poll_stop() 과 sw_tick_1ms() 를 부른다.
 */
#include <avr/io.h>
#include <avr/interrupt.h>
#include "StepMotor.h"
#include "switch.h"

#ifndef PI
#define PI 3.1415926535
#endif

/* ---- 여자 방식에 따른 위상 증가량 ---- */
#if   PHASE_MODE == 0          /* 1-2상 : 8단계 모두 사용 */
#define PHASE_INC    1
#define PHASE_START  0
#define STEPS_PER_REV 400.0
#elif PHASE_MODE == 1          /* 1상 : 홀수 인덱스, 코일 1개만 사용 */
#define PHASE_INC    2
#define PHASE_START  1
#define STEPS_PER_REV 200.0
#else                          /* 2상 : 짝수 인덱스, 코일 2개 사용 */
#define PHASE_INC    2
#define PHASE_START  0
#define STEPS_PER_REV 200.0
#endif

static const uint8_t tableL[8] = L_PHASE_TABLE;
static const uint8_t tableR[8] = R_PHASE_TABLE;
static const int8_t  fwd_sign[2] = {L_FWD_SIGN, R_FWD_SIGN};

typedef struct {
	uint8_t  phase;      /* 현재 위상 0~7 */
	int8_t   dir;        /* +1 전진, -1 후진, 0 고정 */
	uint16_t target;     /* 목표 스텝 수 */
	uint16_t count;      /* 진행한 스텝 수 */
	uint16_t restart;    /* 출발 후 진행 스텝. RAMP_STEPS 까지 저속 제한을 건다 */
	uint8_t  running;
} Motor;

static volatile Motor    mot[2];          /* 0 = 왼쪽, 1 = 오른쪽 */
static volatile uint8_t  g_profile;
static volatile uint16_t g_speed = SPEED_FAST;
static volatile uint8_t  g_cont;          /* 1 이면 목표 없는 연속 회전 */

/* 조향 보정 주행 상태.
 * center_target : motor_start_distance() 의 목표. 두 바퀴 스텝을 합쳐 센다.
 * steering      : motor_set_correction() 으로 받은 좌우 속도 차이
 * steer_on      : 1 이면 interval() 이 steering 을 적용한다 */
static volatile uint16_t center_target, center_count;
static volatile int16_t  steering;
static volatile uint8_t  steer_on;
static volatile uint8_t  button_stopped;

/* ================= Timer0 1ms 시계 ================= */
static volatile uint32_t g_ms = 0;

ISR(TIMER0_COMP_vect)
{
	g_ms++;
	motor_poll_stop();     /* 주행 중 버튼이 눌리면 즉시 정지 */
	sw_tick_1ms();         /* 스위치 디바운스 */
}

uint32_t millis(void)
{
	uint32_t t;
	uint8_t s = SREG;
	cli();
	t = g_ms;
	SREG = s;
	return t;
}

void delay_us(uint16_t us)
{
	/* 16MHz 에서 1us = 16클럭. 루프 자체가 약 4클럭을 쓴다 */
	while (us--) {
		__builtin_avr_delay_cycles(12);
	}
}

void delay_ms(uint16_t ms)
{
	if (!(SREG & (1 << SREG_I))) {   /* 인터럽트가 꺼져 있으면 Timer0 시계가 멈추므로 루프로 대신한다 */
		while (ms--) delay_us(1000);
		return;
	}
	uint32_t start = millis();
	while ((uint32_t)(millis() - start) < ms) {
	}
}

/* ================= 하드웨어 보조 ================= */
static void out(uint8_t m)
{
	if (m == 0) PORTD = (uint8_t)((PORTD & 0x0F) | (uint8_t)(tableL[mot[0].phase] << 4));
	else        PORTE = (uint8_t)((PORTE & 0x0F) | (uint8_t)(tableR[mot[1].phase] << 4));
}

static void tstart(uint8_t m, uint16_t iv)
{
	/* 클럭을 켜고 바로 TCNT 를 설정한 뒤 남은 오버플로 플래그를 지운다 */
	if (m == 0) {
		TCCR1B = (1 << CS12);            /* 분주 256 */
		TCNT1  = (uint16_t)(65536UL - iv);
		TIFR   = (1 << TOV1);
	} else {
		TCCR3B = (1 << CS32);
		TCNT3  = (uint16_t)(65536UL - iv);
		ETIFR  = (1 << TOV3);
	}
}

static void tstop(uint8_t m)
{
	if (m == 0) TCCR1B = 0;
	else        TCCR3B = 0;
}

/* n 스텝 진행했을 때의 스텝 간격. SPEED_SLOW 에서 g_speed 까지 직선으로 줄어든다 */
static uint16_t ramp(uint16_t n)
{
	uint16_t fast = g_speed;
	if (fast >= SPEED_SLOW || n >= RAMP_STEPS) return fast;
	return (uint16_t)(SPEED_SLOW - (uint32_t)(SPEED_SLOW - fast) * n / RAMP_STEPS);
}

/* 다음 스텝까지의 간격을 정한다. 속도 프로파일, 출발 직후 저속 제한, 조향 보정 순으로 적용한다. */
static uint16_t interval(uint8_t m)
{
	volatile Motor *p = &mot[m];
	uint16_t iv;

	if (g_cont) {
		iv = g_speed;
	} else {
		/* motor_start_distance() 구간은 두 바퀴 합계로 진행량을 본다 */
		uint16_t done = center_target ? center_count / 2U : p->count;
		uint16_t left = center_target ? (center_target - center_count) / 2U
		                              : ((p->target > done) ? (uint16_t)(p->target - 1 - done) : 0);
		switch (g_profile) {
		case PROFILE_TRAP:  iv = ramp(done < left ? done : left); break;
		case PROFILE_ACCEL: iv = ramp(done); break;
		case PROFILE_DECEL: iv = ramp(left); break;
		default:            iv = g_speed;    break;
		}
	}
	uint16_t lim = ramp(p->restart);      /* 출발 직후에는 저속부터 */
	if (iv < lim) iv = lim;

	if (steer_on) {
		int16_t adjust = steering;
		/* 목표 거리가 있는 구간은 시작과 끝 근처에서 보정량을 선형으로 줄인다.
		 * 연속주행은 끝이 없으므로 그대로 적용한다. */
		if (!g_cont && center_target) {
			uint16_t done = center_count / 2U;
			uint16_t remaining = (center_target - center_count) / 2U;
			uint16_t edge = done < remaining ? done : remaining;
			if (edge < RAMP_STEPS) adjust = (int32_t)adjust * edge / RAMP_STEPS;
		}
		iv = m ? iv + adjust : iv - adjust;
	}
	if (iv < 20) iv = 20;                 /* 안전 하한 */
	return iv;
}

static void step_isr(uint8_t m)
{
	volatile Motor *p = &mot[m];

	if (!p->running) { tstop(m); return; }

	if (p->dir * fwd_sign[m] > 0) p->phase = (uint8_t)((p->phase + PHASE_INC) & 7);
	else                          p->phase = (uint8_t)((p->phase + 8 - PHASE_INC) & 7);
	out(m);

	if (p->restart < RAMP_STEPS) p->restart++;
	if (g_cont) {
		p->count++;      /* 연속주행도 거리 추적용으로 스텝을 센다. 자동 정지는 없다 */
	} else {
		if (center_target) {
			++center_count;
			if (center_count >= center_target) { motor_stop(); return; }
		}
		p->count++;
		if (!center_target && p->count >= p->target) {      /* 목표 도달 -> 이 바퀴만 정지 */
			tstop(m);
			p->running = 0;
			return;
		}
	}

	uint16_t reload = (uint16_t)(65536UL - interval(m));
	if (m == 0) TCNT1 = (uint16_t)(TCNT1 + reload);
	else        TCNT3 = (uint16_t)(TCNT3 + reload);
}

ISR(TIMER1_OVF_vect) { step_isr(0); }
ISR(TIMER3_OVF_vect) { step_isr(1); }

/* ================= 초기화 / 저수준 ================= */
void InitializeStepMotor(void)
{
	uint8_t s = SREG;
	cli();

	/* JTAG 해제 : JTD 를 4클럭 안에 두 번 써야 적용된다. PF4~PF7 을 LED 용 GPIO 로 쓰기 위해서다 */
	uint8_t jtd = MCUCSR | (1 << JTD);
	MCUCSR = jtd;
	MCUCSR = jtd;

	/* Timer0 : CTC, 분주 64, OCR0 = 249 -> 1ms. ATmega128 Timer0 은 CS02 하나가 /64 다 */
	TCCR0 = 0;
	TCNT0 = 0;
	OCR0  = 249;
	TIFR  = (1 << OCF0);
	TIMSK |= (1 << OCIE0);
	TCCR0 = (1 << WGM01) | (1 << CS02);

	SREG = s;

	motor_init();
}

void motor_init(void)
{
	uint8_t s = SREG;
	cli();
	/* 상위 4비트만 출력으로. PD0/PD1 은 스위치 입력이라 건드리지 않는다 */
	PORTD &= 0x0F; DDRD |= 0xF0;
	PORTE &= 0x0F; DDRE |= 0xF0;

	TCCR1A = 0; TCCR1B = 0; TCCR1C = 0;
	TCCR3A = 0; TCCR3B = 0; TCCR3C = 0;
	TIFR   = (1 << TOV1);
	ETIFR  = (1 << TOV3);
	TIMSK  |= (1 << TOIE1);
	ETIMSK |= (1 << TOIE3);

	for (uint8_t m = 0; m < 2; m++) {
		mot[m].phase = PHASE_START;
		mot[m].dir = 0; mot[m].target = 0; mot[m].count = 0;
		mot[m].restart = RAMP_STEPS; mot[m].running = 0;
	}
	g_cont = 0;
	SREG = s;
}

void motor_move(int8_t dirL, int8_t dirR, uint16_t stepsL, uint16_t stepsR,
                uint8_t profile, uint16_t speed)
{
	uint8_t s = SREG;
	cli();
	tstop(0); tstop(1);
	center_target = center_count = 0; steering = 0; button_stopped = 0; steer_on = 0;
	g_cont = 0;
	g_profile = profile;
	g_speed = speed ? speed : SPEED_FAST;

	mot[0].dir = dirL; mot[0].target = stepsL;
	mot[1].dir = dirR; mot[1].target = stepsR;
	for (uint8_t m = 0; m < 2; m++) {
		mot[m].count = 0;
		mot[m].restart = RAMP_STEPS;
		mot[m].running = (mot[m].target != 0 && mot[m].dir != 0);
	}
	out(0); out(1);                       /* 고정 바퀴도 현재 위상으로 여자해 정지 토크를 낸다 */
	for (uint8_t m = 0; m < 2; m++)
		if (mot[m].running) tstart(m, interval(m));
	SREG = s;
}

uint8_t motor_busy(void)
{
	return (mot[0].running || mot[1].running) ? 1 : 0;
}

uint16_t motor_count(uint8_t left)
{
	uint16_t c;
	uint8_t s = SREG;
	cli();
	c = mot[left ? 0 : 1].count;
	SREG = s;
	return c;
}

void motor_wait(void)
{
	while (motor_busy()) {
	}
}

void motor_run(int8_t dirL, int8_t dirR, uint16_t speed)
{
	uint8_t s = SREG;
	cli();
	tstop(0); tstop(1);
	center_target = center_count = 0; steering = 0; button_stopped = 0; steer_on = 0;
	g_cont = 1;
	g_profile = PROFILE_CONST;
	g_speed = speed ? speed : SPEED_FAST;
	mot[0].dir = dirL;
	mot[1].dir = dirR;
	for (uint8_t m = 0; m < 2; m++) {
		mot[m].count = 0;
		mot[m].restart = 0;               /* 저속에서 출발해 speed 까지 가속 */
		mot[m].running = (mot[m].dir != 0);
	}
	out(0); out(1);
	for (uint8_t m = 0; m < 2; m++)
		if (mot[m].running) tstart(m, interval(m));
	SREG = s;
}

void motor_stop(void)
{
	uint8_t s = SREG;
	cli();
	tstop(0); tstop(1);
	mot[0].running = mot[1].running = 0;
	g_cont = 0;
	SREG = s;
}

void motor_release(void)
{
	motor_stop();
	PORTD &= 0x0F;
	PORTE &= 0x0F;
}

/* ================= 단위 변환 ================= */
/* 거리 -> 스텝 : mm / (π x 바퀴 지름) x 1회전 스텝 x 보정 */
uint16_t mm_to_steps(uint16_t mm)
{
	double st = (double)mm * STEPS_PER_REV / (PI * WHEEL_DIA_MM) * DIST_CAL;
	return (uint16_t)(st + 0.5);
}

/* 각도 -> 바퀴 스텝
 *  피벗   : 회전 반지름 = TRACK      -> 호 길이 = 2πT x deg/360
 *  제자리 : 회전 반지름 = TRACK / 2  -> 호 길이 =  πT x deg/360, 양 바퀴 각각 */
uint16_t deg_to_steps(uint16_t deg)
{
#if TURN_STYLE == 0
	double st = 2.0 * TRACK_MM * deg * STEPS_PER_REV / (360.0 * WHEEL_DIA_MM) * TURN_CAL;
#else
	double st = TRACK_MM * deg * STEPS_PER_REV / (360.0 * WHEEL_DIA_MM) * SPIN_CAL;
#endif
	return (uint16_t)(st + 0.5);
}

/* ================= 블로킹 이동 ================= */
void go_steps(int8_t dir, uint16_t steps, uint8_t profile, uint16_t speed)
{
	motor_move(dir, dir, steps, steps, profile, speed);
	motor_wait();
}

#if TURN_USE_RAMP
#define TURN_PROFILE PROFILE_TRAP
#else
#define TURN_PROFILE PROFILE_CONST
#endif

/* 우회전. 피벗은 오른쪽 고정 + 왼쪽 전진, 제자리는 왼쪽 전진 + 오른쪽 후진 */
void turn_cw(uint16_t deg)
{
	uint16_t st = deg_to_steps(deg);
#if TURN_STYLE == 0
	motor_move(DIR_FWD, DIR_HOLD, st, 0, TURN_PROFILE, SPEED_TURN);
#else
	motor_move(DIR_FWD, DIR_REV, st, st, TURN_PROFILE, SPEED_TURN);
#endif
	motor_wait();
}

/* 좌회전. 피벗은 왼쪽 고정 + 오른쪽 전진, 제자리는 왼쪽 후진 + 오른쪽 전진 */
void turn_ccw(uint16_t deg)
{
	uint16_t st = deg_to_steps(deg);
#if TURN_STYLE == 0
	motor_move(DIR_HOLD, DIR_FWD, 0, st, TURN_PROFILE, SPEED_TURN);
#else
	motor_move(DIR_REV, DIR_FWD, st, st, TURN_PROFILE, SPEED_TURN);
#endif
	motor_wait();
}

/* ================= 교재 호환 함수 ================= */
void Direction(int mode)
{
	switch (mode) {
	case FORWARD: go_steps(DIR_FWD, mm_to_steps(BLOCK_MM), PROFILE_TRAP, SPEED_FAST); break;
	case HALF:    go_steps(DIR_FWD, mm_to_steps(BLOCK_MM / 2), PROFILE_TRAP, SPEED_FAST); break;
	case LEFT:    turn_ccw(90);  break;
	case RIGHT:   turn_cw(90);   break;
	case BACK:    turn_cw(180);  break;
	default: break;
	}
}

void Acceleration(int mode)
{
	uint16_t st = mm_to_steps(BLOCK_MM);
	switch (mode) {
	case ACCEL:   go_steps(DIR_FWD, st, PROFILE_ACCEL, SPEED_FAST); break;
	case DEACCEL: go_steps(DIR_FWD, st, PROFILE_DECEL, SPEED_FAST); break;
	default:      go_steps(DIR_FWD, st, PROFILE_CONST, SPEED_FAST); break;  /* NOACCEL */
	}
}

/* ================= 조향 보정 주행 ================= */
/* 정해진 거리를 가속-정속-감속으로 간다. 가감속 구간도 steps 안에 포함된다. */
void motor_start_distance(uint16_t steps)
{
	uint8_t saved = SREG;
	cli();
	motor_move(DIR_FWD, DIR_FWD, steps, steps, PROFILE_TRAP, SPEED_FAST);
	center_target = (uint16_t)(2U * steps);
	center_count = 0; steering = 0; button_stopped = 0;
	steer_on = 1;
	SREG = saved;
}

/* 목표 없이 직진을 계속한다. 진행 거리는 호출부가 motor_count() 로 추적한다. */
void motor_run_corrected(uint16_t speed)
{
	uint8_t saved = SREG;
	motor_run(DIR_FWD, DIR_FWD, speed);
	cli();
	steer_on = 1;
	SREG = saved;
}

void motor_set_correction(int16_t value)
{
	uint8_t saved = SREG;
	if (value > CORRECTION_LIMIT) value = CORRECTION_LIMIT;
	if (value < -CORRECTION_LIMIT) value = -CORRECTION_LIMIT;
	cli(); steering = value; SREG = saved;
}

void motor_poll_stop(void)
{
	if (motor_busy() && (btn_down(BTN1) || btn_down(BTN2))) {
		button_stopped = 1; motor_stop();
	}
}

uint8_t motor_stopped_by_button(void) { return button_stopped; }

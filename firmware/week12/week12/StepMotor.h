/*
 * StepMotor.h - 스텝 모터 구동과 보드 공통 타이밍
 *
 *  왼쪽 모터  : PD4~PD7, Timer1 오버플로 인터럽트로 1스텝씩 구동
 *  오른쪽 모터 : PE4~PE7, Timer3 오버플로 인터럽트로 1스텝씩 구동
 *  Timer0     : 1ms 시계. millis(), delay_ms(), 버튼 디바운스, 버튼 비상정지에 쓴다.
 *
 *  모터: Nidec KH42HM2-901, 2상 하이브리드, 1.8도/step. 1-2상 여자로 400스텝/회전.
 */
#ifndef STEPMOTOR_H_
#define STEPMOTOR_H_

#include <stdint.h>

#ifndef TRUE
#define TRUE  1
#endif
#ifndef FALSE
#define FALSE 0
#endif

/* ---- 보드 공통 타이밍 ----
 * <util/delay.h> 대신 Timer0 1ms 인터럽트 기반 지연을 쓴다.
 * JTAG 해제와 Timer0 설정은 InitializeStepMotor() 가 함께 처리한다. */
uint32_t millis(void);              /* 부팅 후 경과 시간, ms */
void     delay_ms(uint16_t ms);
void     delay_us(uint16_t us);     /* 사이클 루프로 만든 짧은 지연 */

/* ---- 여자 방식 ----
 * 0 = 1-2상, 400스텝/회전   1 = 1상, 200스텝/회전   2 = 2상, 200스텝/회전 */
#define PHASE_MODE      0

/* 1-2상 8단계 위상표. 포트 상위 4비트로 출력한다.
 * 짝수 인덱스 9,A,6,5 는 2상 패턴, 홀수 인덱스 8,2,4,1 은 1상 패턴이다. */
#define L_PHASE_TABLE   {0x9, 0x8, 0xA, 0x2, 0x6, 0x4, 0x5, 0x1}
#define R_PHASE_TABLE   {0x9, 0x1, 0x5, 0x4, 0x6, 0x2, 0xA, 0x8}

/* 바퀴가 반대로 돌면 그 바퀴만 1 과 -1 을 바꾼다 */
#define L_FWD_SIGN      1
#define R_FWD_SIGN      1

/* ---- 기구 치수, mm ---- */
#define WHEEL_DIA_MM    51.0    /* 바퀴 지름 */
#define TRACK_MM        82.0    /* 좌우 바퀴 중심 간격 */
#define BLOCK_MM        150     /* 미로 한 칸 길이 */

/* ---- 실측 보정 배율 ----
 * 실제 이동량이 목표와 다르면 배율에 "목표 / 실제" 를 곱한다.
 *  DIST_CAL : 직진 거리 보정
 *  TURN_CAL : 피벗 회전 각도 보정, TURN_STYLE 0 일 때만 쓴다
 *  SPIN_CAL : 제자리 회전 각도 보정, TURN_STYLE 1 일 때 쓴다 */
#define DIST_CAL        1.0
#define TURN_CAL        1.2531
#define SPIN_CAL        1.02

/* 회전 방식 : 0 = 피벗, 한쪽 바퀴 고정   1 = 제자리, 양 바퀴 반대 방향 */
#define TURN_STYLE      1

/* ---- 속도 ----
 * 값은 한 스텝 사이의 타이머 카운트 수다. 분주비 256 이라 1카운트 = 16us 이고,
 * 작을수록 빠르다. TCNT_TO_TICKS() 로 교재의 TCNT 값을 그대로 쓸 수 있다. */
#define TCNT_TO_TICKS(t) ((uint16_t)(65536UL - (t)))
#define SPEED_SLOW      TCNT_TO_TICKS(65200)   /* 5.38ms/step, 약 75mm/s : 가속 시작, 감속 끝 */
#define SPEED_FAST      TCNT_TO_TICKS(65400)   /* 2.18ms/step, 약 184mm/s : 직진 최고 속도 */
#define SPEED_TURN      TCNT_TO_TICKS(65300)   /* 3.78ms/step, 약 106mm/s : 회전 */
#define RAMP_STEPS      187     /* 가감속 구간 길이, 약 75mm */
#define TURN_USE_RAMP   1       /* 1 이면 회전도 가속-정속-감속 */

/* motor_set_correction() 의 조향 보정 상한 */
#define CORRECTION_LIMIT 40

/* ---- 방향 ---- */
#define DIR_FWD   1
#define DIR_REV  (-1)
#define DIR_HOLD  0          /* 그 바퀴는 현재 위상을 유지한 채 고정 */

/* ---- 속도 프로파일 ---- */
#define PROFILE_CONST   0    /* 등속 */
#define PROFILE_TRAP    1    /* 가속 -> 정속 -> 감속 */
#define PROFILE_ACCEL   2    /* 가속 -> 정속 */
#define PROFILE_DECEL   3    /* 정속 -> 감속 */

/* ---- 초기화, 저수준 구동 ---- */
void     InitializeStepMotor(void);  /* JTAG 해제 + Timer0 1ms 시계 + motor_init() */
void     motor_init(void);
/* 두 바퀴 이동을 시작만 하고 바로 리턴한다. 끝까지 기다리려면 motor_wait() */
void     motor_move(int8_t dirL, int8_t dirR, uint16_t stepsL, uint16_t stepsR,
                    uint8_t profile, uint16_t speed);
uint8_t  motor_busy(void);
void     motor_wait(void);
void     motor_run(int8_t dirL, int8_t dirR, uint16_t speed);  /* 목표 없이 연속 회전 */
void     motor_stop(void);       /* 즉시 정지, 코일 전류는 유지 */
void     motor_release(void);    /* 정지 후 코일 전류까지 차단 */
uint16_t motor_count(uint8_t left);  /* 현재 동작에서 진행한 스텝 수. left=1 이면 왼쪽 바퀴 */

/* ---- 단위 변환 ---- */
uint16_t mm_to_steps(uint16_t mm);
uint16_t deg_to_steps(uint16_t deg);      /* TURN_STYLE 에 맞춘 바퀴 스텝 수 */

/* ---- 블로킹 이동 ---- */
void go_steps(int8_t dir, uint16_t steps, uint8_t profile, uint16_t speed);
void turn_cw(uint16_t deg);
void turn_ccw(uint16_t deg);

/* ---- 교재 호환 함수 ---- */
#define FORWARD  4
#define LEFT     5
#define RIGHT    6
#define BACK     7
#define HALF     8
#define ACCEL    10
#define DEACCEL  11
#define NOACCEL  12
void Direction(int mode);       /* FORWARD 1칸, HALF 반 칸, LEFT/RIGHT 90도, BACK 180도 */
void Acceleration(int mode);    /* ACCEL, NOACCEL, DEACCEL 모두 한 칸씩 이동 */

/* ---- 조향 보정 주행 ----
 * motor_start_distance() : 정해진 스텝만큼 가속-정속-감속으로 직진한다.
 * motor_run_corrected()  : 목표 없이 직진을 계속한다. motor_stop() 으로 멈춘다.
 * 두 함수 모두 달리는 동안 motor_set_correction() 값으로 좌우 속도를 벌린다.
 * 양수면 왼쪽이 빨라져 오른쪽으로 휜다. */
void    motor_start_distance(uint16_t steps);
void    motor_run_corrected(uint16_t speed);
void    motor_set_correction(int16_t value);

/* Timer0 ISR 이 1ms 마다 부른다. 모터가 도는 중 버튼이 눌리면 즉시 정지한다. */
void    motor_poll_stop(void);
uint8_t motor_stopped_by_button(void);   /* 마지막 정지가 버튼 때문이면 1 */

#endif /* STEPMOTOR_H_ */

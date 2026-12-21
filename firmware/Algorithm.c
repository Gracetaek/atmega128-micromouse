/*
 * Algorithm.c - week12 마이크로마우스 주행 알고리즘과 main()
 *
 * 우수법으로 미로를 탐색하면서 지도를 만들고, 그 지도에서 등고선 방식으로
 * 최단 경로를 계산해 주행한다.
 *
 * [모드] SW1 로 모드를 바꾸고 SW2 로 실행한다. 아래 번호는 LED 표시 기준 1~8 이고
 *        코드의 mode 변수는 0~7 이다.
 *   모드1  LED1       가감속 직진 시험 : 1칸 가속, 3칸 등속, 1칸 감속
 *   모드2  LED2       센서 확인 : SW2 를 누르고 있는 동안 센서값을 UART 와 LED 로 표시
 *   모드3  LED3       센서 기준값 측정 : 전방 벽, 좌측 벽, 우측 벽, 중앙 자세 순서
 *   모드4  LED4       우수법 탐색 주행. 끝나면 지도, 목표 칸, 주행 로그를 EEPROM 에 저장
 *   모드5  LED2+LED4  EEPROM 의 지도, 목표 칸, 주행 로그를 UART 로 출력
 *   모드6  LED1+LED3  지도와 주행 로그 초기화
 *   모드7  LED2+LED3  최단 경로 계산 결과를 UART 로 출력
 *   모드8  LED1+LED4  최단 경로 주행
 *
 * [좌표] 출발 칸이 (0,0) 이고 북쪽을 보고 출발한다. 북쪽이 +y, 동쪽이 +x 다.
 *        방향 번호는 0 북, 1 동, 2 남, 3 서 이다.
 *
 * [EEPROM 배치]
 *   0   ~ 255   지도 Maze[16][16]
 *   256 ~ 257   목표 칸 x, y. 0x7F 이면 저장된 목표 없음
 *   512 ~       주행 로그. 헤더 8바이트 + 판단 1회당 8바이트
 *
 * 주행 중에는 UART 를 PC 에 연결하지 않으므로, 결과는 EEPROM 에 저장해 두고
 * 나중에 모드5 로 꺼내 본다. 지도 출력 형식은 PC 의 MATLAB 스크립트
 * visualize_maze.m 이 읽는 형식에 맞춰져 있다.
 */
#include "Sensor.h"
#include "StepMotor.h"
#include "LED.h"
#include "switch.h"
#include "Algorithm.h"
#include <avr/interrupt.h>
#include <avr/eeprom.h>
#include <stdio.h>
#include <string.h>

/* ====================================================================
 * 공통 설정
 * ==================================================================== */
#define SENSOR_MIN_VALID 4U  /* 모드3 측정값이 이보다 작으면 측정 실패로 본다 */
#define CONTROL_MS       5U  /* 주행 중 중앙 보정과 센서 감시 주기, ms */

/* 중앙 보정은 좌우 벽이 모두 있을 때만 건다. 측정값이 중앙 기준값의
 * 1/WALL_GATE_DIVISOR 보다 작으면 그쪽 벽이 없다고 본다. */
#define WALL_GATE_DIVISOR 2U

/* 센서 평균 필터. 2^shift 개를 더해 shift 만큼 오른쪽으로 민다.
 * 한 번 읽는 데 약 0.3ms 가 걸려서, 달리는 중에는 4개, 멈춰 있을 때는 8개를 쓴다. */
#define SENSOR_AVG_SHIFT_RUN   2U
#define SENSOR_AVG_SHIFT_STOP  3U

/* 벽 판정 기준. 측정값이 모드3 기준값의 NUM/DEN 배보다 크면 벽이다.
 * 정지 중 판단, 주행 중 전방 조기 정지, 주행 중 옆 입구 감시가 모두 이 기준 하나를 쓴다. */
#define LW_THRESH_NUM      1U
#define LW_THRESH_DEN      2U

/* 센서가 벽과 열림 경계에서 깜빡일 수 있으므로, 연속으로 이만큼 열림이 나와야
 * 입구 모서리로 인정한다. */
#define EDGE_CONFIRM       3U

#define LW_READ_DELAY_MS   100U  /* 정지 후 센서를 읽기 전 대기 */
#define LW_SETTLE_MS       200U  /* 회전 직후 안정화 대기 */

/* 중앙 보정 비례 게인. 보정량 = 오차 x NUM / DEN, ±CENTER_ADJ_MAX 로 제한한다.
 * DEN 을 키우면 약하고 부드럽게, 줄이면 강하고 빠르게 반응한다. */
#define CENTER_KP_NUM    1
#define CENTER_KP_DEN    8
#define CENTER_ADJ_MAX   20

/* 우회전 진입 거리. 옆 센서가 "열림"으로 바뀌는 순간 센서는 입구 앞쪽 모서리에 있다.
 * 모터 축을 입구 중앙에 놓으려면 통로폭/2 + 센서-축 간격만큼 더 가야 한다.
 * 회전 위치가 어긋나면 이 두 값을 고친다. */
#define PATH_WIDTH_MM    138U   /* 통로 폭 = 칸 150 - 벽 두께 12 */
#define SENSOR_AXIS_MM   47U    /* 옆 센서와 모터 축 사이 거리 */

/* 우수법 목표 칸. 둘 다 0 이상이면 그 칸에 도착했을 때 멈춘다.
 * -1 이면 목표 없이 버튼으로 멈추고, 멈춘 칸이 최단 경로의 목표가 된다. */
#define LW_GOAL_X          (-1)
#define LW_GOAL_Y          (-1)

/* 1 이면 우수법 판단마다 UART 로 한 줄씩 출력한다. 한 줄 전송에 약 40ms 가 걸리고
 * 그동안 중앙 보정이 멈춘다. 같은 정보가 EEPROM 주행 로그에도 남는다. */
#define LW_LOG             1

typedef enum { LW_STRAIGHT = 0, LW_LEFT, LW_RIGHT, LW_UTURN } LwAction;

static const char *const ACT_NAME[4] = { "STRAIGHT", "LEFT", "RIGHT", "UTURN" };
static const int8_t LW_DX[4] = { 0, 1, 0, -1 };   /* 방향별 x 증가량, 북 동 남 서 */
static const int8_t LW_DY[4] = { 1, 0, -1, 0 };

/* ====================================================================
 * 전역 상태
 * ==================================================================== */
static int mode;

/* 모드3 에서 측정하는 기준값
 * StandardSensor[]       : 전방, 좌, 우 벽에 대해 판단 자세에서 잰 값. 벽 판정 기준
 * CenterStandardSensor[] : 통로 중앙에 섰을 때의 좌, 우 값. 중앙 보정 목표 */
static unsigned int StandardSensor[3];
static unsigned int CenterStandardSensor[3];
static uint8_t calibrated;

/* 주행 중 adjustmouse() 가 정하는 좌우 보정값. 둘의 차이가 motor_set_correction() 으로 간다 */
static int vel_counter_high_L, vel_counter_high_R;

/* adjustmouse() 가 가장 최근에 읽은 좌우 센서값. 제어 주기 안에 ADC 를 한 번 더
 * 읽을 여유가 없어서, 주행 중 옆 입구 감시는 이 값을 다시 쓴다. */
static int last_right_run;
static int last_left_run;

/* 우수법 주행 상태 */
static int8_t  lw_x, lw_y;
static uint8_t lw_h;              /* 0 북, 1 동, 2 남, 3 서 */

/* 전방 정지 래치. 달리다 전방 벽으로 멈추면 1 이 된다. 바로 다음 판단은 전방을
 * 다시 재지 않고 막힌 것으로 확정한다. 주행 중 4샘플 판정과 정지 후 8샘플 판정이
 * 임계값 근처에서 엇갈리면 직진과 정지를 반복하며 벽 쪽으로 기어가기 때문이다. */
static uint8_t lw_front_stop;

/* 우측 입구 정지 래치. cruise_corrected() 가 주행 중 우측 입구를 잡아 입구 중앙에
 * 멈추면 1 이 된다. 이때 lw_move() 는 회전 전 진입 전진을 건너뛴다. */
static uint8_t lw_at_opening;

/* 회전 직후 직진 강제. 우회전 직후 오른쪽 센서는 방금 나온 통로를 보고 있어서
 * 다시 "열림"으로 판정된다. 그래서 회전 다음 판단은 전방이 열려 있으면 직진으로
 * 고정해, 돈 방향의 칸으로 실제로 들어간 뒤에 다시 판단하게 한다. */
static uint8_t lw_force_straight;

/* cruise_corrected() 가 끝날 때 그 직진에서 실제로 간 스텝 수. 좌표 갱신과 로그에 쓴다 */
static uint16_t lw_last_travel;

/* ====================================================================
 * 센서와 UART
 * ==================================================================== */
static unsigned int readSensorAvg(uint8_t si, uint8_t shift)
{
    unsigned long sum = 0;
    uint16_t n = (uint16_t)(1U << shift);
    uint16_t i;
    for (i = 0; i < n; i++)
    {
        sum += readSensor(si);
    }
    return (unsigned int)(sum >> shift);
}

/* 1 이면 벽이 있다. raw 는 호출부가 이미 읽은 센서값이다. */
static uint8_t lw_is_wall(uint8_t si, unsigned int raw)
{
    unsigned long th = (unsigned long)StandardSensor[si] * LW_THRESH_NUM / LW_THRESH_DEN;
    return (raw > th) ? 1 : 0;
}

/* 주행 중 전방 벽 조기 감지. 1 이면 바로 멈춰야 한다. */
static uint8_t front_obstacle(void)
{
    return lw_is_wall(FRONT_SENSOR, readSensorAvg(FRONT_SENSOR, SENSOR_AVG_SHIFT_RUN));
}

/* adjustmouse() 가 마지막으로 읽은 값으로 옆 벽 유무를 판정한다. ADC 를 다시 읽지 않는다. */
static uint8_t side_wall_now(uint8_t si)
{
    int v = (si == LEFT_SENSOR) ? last_left_run : last_right_run;
    return lw_is_wall(si, (unsigned int)v);
}

/* printf 출력을 UART1 로 보낸다 */
static int uart_putchar(char c, FILE *stream)
{
    (void)stream;
    if (c == '\n') UART1_Transmit('\r');
    UART1_Transmit(c);
    return 0;
}
static FILE uart_stdout = FDEV_SETUP_STREAM(uart_putchar, NULL, _FDEV_SETUP_WRITE);

/* ====================================================================
 * 직진 제어
 * ==================================================================== */

/* 중앙 보정. 좌우 벽이 둘 다 있을 때만, 중앙 기준값과의 오차에 비례해 보정량을 정한다.
 * 한쪽이라도 벽이 없으면 보정 없이 직진한다. 보정을 걸었으면 1 을 돌려준다.
 *  errR > 0 : 오른쪽 벽이 기준보다 멀다 -> 왼쪽에 붙어 있다 -> 왼쪽 바퀴를 빠르게
 *  errL > 0 : 왼쪽 벽이 기준보다 멀다 -> 오른쪽에 붙어 있다 -> 오른쪽 바퀴를 빠르게 */
static int adjustmouse(void)
{
    int adjLeftSensor, adjRightSensor;
    int errR, errL, err, adj;

    adjLeftSensor = (int)readSensorAvg(LEFT_SENSOR, SENSOR_AVG_SHIFT_RUN);
    adjRightSensor = (int)readSensorAvg(RIGHT_SENSOR, SENSOR_AVG_SHIFT_RUN);
    last_right_run = adjRightSensor;
    last_left_run = adjLeftSensor;

    if ((adjRightSensor < (int)(CenterStandardSensor[RIGHT_SENSOR] / WALL_GATE_DIVISOR))
        || (adjLeftSensor < (int)(CenterStandardSensor[LEFT_SENSOR] / WALL_GATE_DIVISOR)))
    {
        vel_counter_high_L = 0;
        vel_counter_high_R = 0;
        return 0;
    }

    errR = (int)CenterStandardSensor[RIGHT_SENSOR] - adjRightSensor;
    errL = (int)CenterStandardSensor[LEFT_SENSOR] - adjLeftSensor;
    err = errR - errL;

    adj = (err * CENTER_KP_NUM) / CENTER_KP_DEN;
    if (adj > CENTER_ADJ_MAX) adj = CENTER_ADJ_MAX;
    if (adj < -CENTER_ADJ_MAX) adj = -CENTER_ADJ_MAX;

    vel_counter_high_L = adj;
    vel_counter_high_R = -adj;

    return (adj != 0) ? 1 : 0;
}

/* 보정값을 모터에 넘긴다. 양수면 왼쪽이 빨라져 오른쪽으로 휜다. */
static void apply_correction(void)
{
    motor_set_correction((int16_t)(vel_counter_high_L - vel_counter_high_R));
}

/* 정해진 스텝만큼 가속-정속-감속으로 직진하며 중앙을 보정한다.
 * check_front 가 1 이면 전방 벽이 잡히는 즉시 멈추고 lw_front_stop 을 세운다.
 * 버튼으로 멈췄으면 1, 그 밖에는 0 을 돌려준다. */
static uint8_t drive_corrected(uint16_t steps, uint8_t check_front)
{
    uint16_t last;
    vel_counter_high_L = 0;
    vel_counter_high_R = 0;
    motor_start_distance(steps);
    last = (uint16_t)millis();
    while (motor_busy())
    {
        if ((uint16_t)((uint16_t)millis() - last) >= CONTROL_MS)
        {
            last = (uint16_t)millis();
            adjustmouse();
            apply_correction();

            if (check_front && front_obstacle())
            {
                lw_front_stop = 1;
                motor_stop();
            }
        }
    }
    return motor_stopped_by_button();
}

/* 우회전 진입 거리를 스텝으로 돌려준다. 탐색과 최단 주행이 같은 값을 쓴다. */
static uint16_t lw_approach_steps(void)
{
    return mm_to_steps((PATH_WIDTH_MM / 2U) + SENSOR_AXIS_MM);
}

/* 이미 motor_run_corrected() 로 달리는 중에 한 칸을 멈추지 않고 지나간다.
 * 진행 거리는 왼쪽 바퀴 스텝 수로 잰다. 보정값은 칸 경계마다 리셋하지 않고 이어간다.
 *
 * 달리는 동안 우측도 감시한다. 이 칸에서 우측 벽을 한 번 본 뒤 열림이
 * EDGE_CONFIRM 번 이어지면 그 지점을 입구 모서리로 보고, 거기서
 * lw_approach_steps() 만큼 더 간 입구 중앙을 새 목표로 삼는다. 벽을 먼저 봐야 하는
 * 이유는 회전 직후 우측이 방금 나온 통로라 열려 있기 때문이다.
 *
 * 돌려주는 값
 *  1 : 한 칸을 끝까지 지났고 모터는 계속 돈다
 *  0 : 멈췄다. 전방 벽이면 lw_front_stop, 입구 중앙이면 lw_at_opening 이 선다.
 *      버튼 정지는 motor_stopped_by_button() 으로 구분한다. */
static uint8_t cruise_corrected(void)
{
    uint16_t block_steps = mm_to_steps(BLOCK_MM);
    uint16_t start = motor_count(1);
    uint16_t last = (uint16_t)millis();
    uint16_t stop_at = 0;        /* 입구 중앙까지의 목표 거리. 0 이면 아직 입구를 못 잡았다 */
    uint16_t edge_at = 0;        /* 우측이 열리기 시작한 지점 */
    uint8_t  armed = 0;          /* 이 칸에서 우측 벽을 본 적이 있는가 */
    uint8_t  open_n = 0;

    while ((uint16_t)(motor_count(1) - start) < (stop_at ? stop_at : block_steps))
    {
        if (!motor_busy())            /* 버튼으로 이미 멈췄다 */
        {
            lw_last_travel = (uint16_t)(motor_count(1) - start);
            return 0;
        }

        if ((uint16_t)((uint16_t)millis() - last) >= CONTROL_MS)
        {
            uint16_t travelled;

            last = (uint16_t)millis();
            adjustmouse();
            apply_correction();

            if (front_obstacle())
            {
                lw_front_stop = 1;
                motor_stop();
                lw_last_travel = (uint16_t)(motor_count(1) - start);
                return 0;
            }

            travelled = (uint16_t)(motor_count(1) - start);

            if (!stop_at)
            {
                if (side_wall_now(RIGHT_SENSOR))
                {
                    armed = 1;
                    open_n = 0;
                }
                else if (armed)
                {
                    if (!open_n) edge_at = travelled;
                    if (++open_n >= EDGE_CONFIRM)
                        stop_at = (uint16_t)(edge_at + lw_approach_steps());
                }
            }
        }
    }

    if (stop_at)                 /* 입구 중앙에 섰다 */
    {
        lw_at_opening = 1;
        motor_stop();
        lw_last_travel = (uint16_t)(motor_count(1) - start);
        return 0;
    }
    lw_last_travel = (uint16_t)(motor_count(1) - start);
    return 1;
}

/* ====================================================================
 * 지도 저장
 * ====================================================================
 * 칸 하나에 1바이트를 쓴다. 하위 4비트는 벽으로 N=1 E=2 S=4 W=8 이고,
 * MAZE_VISITED 비트는 탐색 중 실제로 서 본 칸 표시다. 비트 순서가 방향 번호와
 * 같아서 1 << 방향 으로 바로 쓸 수 있다.
 *
 * 출발 칸이 미로 남서 구석이라 좌표가 음수가 되지 않으므로 MAZE_OFFSET 은 0 이다.
 * 다른 구석에서 출발하면 이 값을 바꾸고 visualize_maze.m 의 값도 같이 바꾼다. */
#define MAZE_X       16U
#define MAZE_Y       16U
#define MAZE_OFFSET  0
#define MAZE_VISITED 0x10U

static uint8_t Maze[MAZE_Y][MAZE_X] = { { 0 } };

/* 통과 기록. 로봇이 실제로 건너간 칸 경계에는 벽이 있을 수 없다. 건널 때마다 그 경계를
 * 양쪽 칸에 "열림 확정"으로 기록하고, 이후 Save_map() 이 그 방향에 벽을 쓰지 못하게 한다.
 * 다른 자리에서 잘못 읽은 벽 하나 때문에 지나온 길이 막혀 최단 경로가 끊기는 것을 막는다.
 * 칸당 4비트라 한 바이트에 두 칸을 담는다. */
static uint8_t MazePassed[MAZE_Y][MAZE_X / 2];

static uint8_t passed_get(int16_t ix, int16_t iy)
{
    uint8_t b = MazePassed[iy][ix >> 1];
    return (uint8_t)((ix & 1) ? (b >> 4) : (b & 0x0FU));
}

/* (ix,iy) 칸의 dir 방향 경계를 통과로 기록하고 그 벽을 지운다. */
static void passed_set(int16_t ix, int16_t iy, uint8_t dir)
{
    if (ix < 0 || ix >= (int16_t)MAZE_X || iy < 0 || iy >= (int16_t)MAZE_Y) return;
    MazePassed[iy][ix >> 1] |= (uint8_t)((ix & 1) ? (dir << 4) : dir);
    Maze[iy][ix] &= (uint8_t)~dir;
}

/* 로봇 기준 전/우/좌 벽 정보를 heading 만큼 비트 회전시켜 절대 방향으로 바꾼 뒤
 * Maze[][] 에 기록한다. 이번에 본 세 방향만 갱신하고 뒤쪽 비트는 그대로 둔다.
 * 통과 기록이 있는 방향에는 벽을 쓰지 않는다. 배열 밖 좌표는 무시한다. */
static void Save_map(uint8_t front, uint8_t right, uint8_t left, uint8_t heading, int8_t x, int8_t y)
{
    uint8_t localWalls, globalWalls, globalMask;
    int16_t ix = (int16_t)x + MAZE_OFFSET;
    int16_t iy = (int16_t)y + MAZE_OFFSET;

    if (ix < 0 || ix >= (int16_t)MAZE_X || iy < 0 || iy >= (int16_t)MAZE_Y) return;

    localWalls  = (uint8_t)((front << 0) | (right << 1) | (left << 3));
    globalWalls = (uint8_t)(((localWalls << heading) | (localWalls >> (4U - heading))) & 0x0FU);
    globalMask  = (uint8_t)(((0x0BU << heading) | (0x0BU >> (4U - heading))) & 0x0FU);

    globalWalls &= (uint8_t)~passed_get(ix, iy);
    Maze[iy][ix] = (uint8_t)((Maze[iy][ix] & (uint8_t)~globalMask) | globalWalls | MAZE_VISITED);
}

/* 지도를 칸당 16진수 한 자리로 출력한다. MATLAB 스크립트가 이 형식을 읽으므로
 * MAZE_VISITED 비트는 빼고 벽 4비트만 찍는다. */
static void print_map(void)
{
    int8_t y, x;
    printf("\r\n--- Maze map (bit: N=1 E=2 S=4 W=8) ---\r\n");
    for (y = (int8_t)(MAZE_Y - 1); y >= 0; y--)
    {
        printf("y=%2d: ", (int)y - MAZE_OFFSET);
        for (x = 0; x < (int8_t)MAZE_X; x++)
        {
            printf("%X ", (unsigned)(Maze[y][x] & 0x0FU));
        }
        printf("\r\n");
    }
    printf("Offset: %d\r\n", (int)MAZE_OFFSET);
    printf("---------------------------------------\r\n");
}

#define EEPROM_MAZE_ADDR ((void *)0)
#define EEPROM_GOAL_ADDR ((uint8_t *)256)
#define SP_GOAL_NONE     0x7F

static void save_goal_to_eeprom(int8_t x, int8_t y)
{
    eeprom_update_byte(EEPROM_GOAL_ADDR, (uint8_t)x);
    eeprom_update_byte(EEPROM_GOAL_ADDR + 1, (uint8_t)y);
}

static void save_map_to_eeprom(void)
{
    eeprom_update_block((const void *)Maze, EEPROM_MAZE_ADDR, sizeof(Maze));
}

/* EEPROM 의 지도를 Maze[][] 로 불러와 목표 칸과 함께 출력한다. */
static void load_and_print_map(void)
{
    eeprom_read_block((void *)Maze, (const void *)EEPROM_MAZE_ADDR, sizeof(Maze));
    print_map();
    printf("Goal: (%d,%d)\r\n",
           (int)(int8_t)eeprom_read_byte((const uint8_t *)EEPROM_GOAL_ADDR),
           (int)(int8_t)eeprom_read_byte((const uint8_t *)EEPROM_GOAL_ADDR + 1));
}

/* SRAM 과 EEPROM 의 지도, 저장된 목표를 모두 지운다. */
static void clear_map(void)
{
    memset(Maze, 0, sizeof(Maze));
    eeprom_update_block((const void *)Maze, EEPROM_MAZE_ADDR, sizeof(Maze));
    save_goal_to_eeprom(SP_GOAL_NONE, SP_GOAL_NONE);
}

/* ====================================================================
 * 우수법 판단과 동작
 * ==================================================================== */

/* 우선순위 : 오른쪽 -> 앞 -> 왼쪽 -> 유턴.
 * 세 방향 모두 벽이 없으면 따라갈 벽이 없으므로 일단 직진한다. */
static LwAction lw_decide(uint8_t wl, uint8_t wf, uint8_t wr)
{
    if (!wl && !wf && !wr) return LW_STRAIGHT;
    if (!wr) return LW_RIGHT;
    if (!wf) return LW_STRAIGHT;
    if (!wl) return LW_LEFT;
    return LW_UTURN;
}

/* 제자리에서 입구 중앙까지 다가간다. 버튼으로 멈췄으면 1 */
static uint8_t lw_approach(void)
{
    return drive_corrected(lw_approach_steps(), 0);
}

/* 회전을 실행한다. 버튼으로 멈췄으면 1. 직진은 right_wall_run() 이 직접 처리한다.
 *  LEFT  : 제자리에서 바로 좌회전
 *  RIGHT : 우측과 전방이 모두 열려 있으면 칸 경계에 서 있는 것이므로, 입구 중앙까지
 *          다가간 뒤 돈다. 이미 입구 중앙에 섰거나 전방이 막혀 멈춘 경우는 바로 돈다.
 *  UTURN : 우회전 두 번 */
static uint8_t lw_move(LwAction a, uint8_t wf, uint8_t wr)
{
    uint8_t at_opening = lw_at_opening;

    lw_at_opening = 0;

    switch (a)
    {
        case LW_LEFT:
            led_write(0x04);                      /* LED3 */
            Direction(LEFT);
            if (motor_stopped_by_button()) return 1;
            delay_ms(LW_SETTLE_MS);
            led_write(0x00);
            return 0;

        case LW_RIGHT:
            led_write(0x08);                      /* LED4 */
            if (!at_opening && !wf && !wr) { if (lw_approach()) return 1; }
            Direction(RIGHT);
            if (motor_stopped_by_button()) return 1;
            delay_ms(LW_SETTLE_MS);
            led_write(0x00);
            return 0;

        default:                                  /* LW_UTURN */
            led_write(0x0C);                      /* LED3 + LED4 */
            Direction(RIGHT);
            if (motor_stopped_by_button()) return 1;
            delay_ms(LW_SETTLE_MS);
            Direction(RIGHT);
            if (motor_stopped_by_button()) return 1;
            delay_ms(LW_SETTLE_MS);
            led_write(0x00);
            return 0;
    }
}

/* 동작 후 방향과 좌표를 갱신한다. 회전은 제자리라 방향만 바뀌고,
 * 직진일 때만 한 칸 전진한다. */
static void lw_update_pose(LwAction a)
{
    if (a == LW_LEFT)  { lw_h = (uint8_t)((lw_h + 3U) & 3U); return; }
    if (a == LW_RIGHT) { lw_h = (uint8_t)((lw_h + 1U) & 3U); return; }
    if (a == LW_UTURN) { lw_h = (uint8_t)((lw_h + 2U) & 3U); return; }
    lw_x = (int8_t)(lw_x + LW_DX[lw_h]);
    lw_y = (int8_t)(lw_y + LW_DY[lw_h]);
}

/* 한 칸 전진을 좌표에 반영하고, 건너간 경계를 양쪽 칸에 통과로 기록한다. */
static void lw_advance(void)
{
    int16_t ox = (int16_t)lw_x + MAZE_OFFSET;
    int16_t oy = (int16_t)lw_y + MAZE_OFFSET;

    lw_update_pose(LW_STRAIGHT);
    passed_set(ox, oy, (uint8_t)(1U << lw_h));                      /* 떠난 칸의 앞쪽 */
    passed_set((int16_t)lw_x + MAZE_OFFSET, (int16_t)lw_y + MAZE_OFFSET,
               (uint8_t)(1U << ((lw_h + 2U) & 3U)));                 /* 들어온 칸의 뒤쪽 */
}

/* ====================================================================
 * 주행 로그
 * ====================================================================
 * 판단 한 번마다 8바이트를 SRAM 에 쌓고, 주행이 끝나면 EEPROM 512번지부터 저장한다.
 * 모드5 에서 지도 다음에 표로 출력한다. 좌표가 실제 위치와 어긋나기 시작한 줄을
 * 찾는 용도라 처음 RUNLOG_MAX 줄만 남긴다.
 *
 * EEPROM 헤더 8바이트 : 총 판단 수 2, 저장한 줄 수 1, 벽 임계값 L/F/R 각 1, 예비 2 */
#define RUNLOG_MAX       100U
#define EEPROM_LOG_ADDR  ((uint8_t *)512)

/* 동작 결과 코드 */
#define LOG_TURN         0U     /* 회전 완료, 좌표 그대로 */
#define LOG_BLOCK        1U     /* 직진 한 칸 완주, 좌표 +1 */
#define LOG_FRONT        2U     /* 직진 중 전방 벽으로 정지. 한 칸 이상 갔으면 좌표 +1 */
#define LOG_OPEN         3U     /* 직진 중 우측 입구 중앙에서 정지. 반 칸 이상 갔으면 좌표 +1 */
#define LOG_BUTTON       4U     /* 버튼 정지 */
#define LOG_F_LATCH      0x10U  /* 전방 정지 래치로 전방 벽을 확정했다 */
#define LOG_F_FORCE      0x20U  /* 회전 직후 직진 강제가 적용됐다 */

typedef struct {
    int8_t  x, y;       /* 판단 직전 좌표 */
    uint8_t hw;         /* bit0-1 방향, bit2 좌벽, bit3 전벽, bit4 우벽, bit5-6 동작 */
    uint8_t res;        /* bit0-3 결과 코드, bit4 래치, bit5 직진 강제 */
    uint8_t trav;       /* 실제 전진 거리, 한 칸 대비 %. 회전은 0 */
    uint8_t sl, sf, sr; /* 센서 원값 / 4 */
} RunLog;

static RunLog   run_log[RUNLOG_MAX];
static uint8_t  run_log_n;      /* 저장한 줄 수 */
static uint16_t run_log_total;  /* 실제 판단 횟수 */

static uint8_t log_sens(unsigned int v)
{
    v >>= 2;
    return (uint8_t)((v > 255U) ? 255U : v);
}

/* 판단 직전 상태를 한 줄 남긴다. 로그가 가득 찼으면 0 을 돌려준다. */
static RunLog *log_begin(uint8_t wl, uint8_t wf, uint8_t wr, LwAction a,
                         unsigned int rl, unsigned int rf, unsigned int rr, uint8_t flags)
{
    RunLog *lg;

    run_log_total++;
    if (run_log_n >= RUNLOG_MAX) return 0;
    lg = &run_log[run_log_n++];
    lg->x = lw_x;
    lg->y = lw_y;
    lg->hw = (uint8_t)(lw_h | (wl << 2) | (wf << 3) | (wr << 4) | ((uint8_t)a << 5));
    lg->res = flags;
    lg->trav = 0;
    lg->sl = log_sens(rl);
    lg->sf = log_sens(rf);
    lg->sr = log_sens(rr);
    return lg;
}

/* 동작이 끝난 뒤 결과 코드와 전진 거리를 채운다. */
static void log_end(RunLog *lg, uint8_t code, uint16_t steps)
{
    unsigned long pct;

    if (!lg) return;
    pct = (unsigned long)steps * 100UL / mm_to_steps(BLOCK_MM);
    lg->res |= code;
    lg->trav = (uint8_t)((pct > 255UL) ? 255UL : pct);
}

static uint8_t log_thresh(uint8_t si)
{
    return log_sens((unsigned int)((unsigned long)StandardSensor[si] * LW_THRESH_NUM / LW_THRESH_DEN));
}

static void save_log_to_eeprom(void)
{
    eeprom_update_word((uint16_t *)EEPROM_LOG_ADDR, run_log_total);
    eeprom_update_byte(EEPROM_LOG_ADDR + 2, run_log_n);
    eeprom_update_byte(EEPROM_LOG_ADDR + 3, log_thresh(LEFT_SENSOR));
    eeprom_update_byte(EEPROM_LOG_ADDR + 4, log_thresh(FRONT_SENSOR));
    eeprom_update_byte(EEPROM_LOG_ADDR + 5, log_thresh(RIGHT_SENSOR));
    eeprom_update_block((const void *)run_log, (void *)(EEPROM_LOG_ADDR + 8),
                        (size_t)run_log_n * sizeof(RunLog));
}

static void clear_log_eeprom(void)
{
    eeprom_update_word((uint16_t *)EEPROM_LOG_ADDR, 0);
    eeprom_update_byte(EEPROM_LOG_ADDR + 2, 0);
}

static void load_and_print_log(void)
{
    static const char *const res_name[5] = { "TURN", "BLOCK", "FRONT", "OPEN", "BUTTON" };
    uint16_t total = eeprom_read_word((const uint16_t *)EEPROM_LOG_ADDR);
    uint8_t n = eeprom_read_byte(EEPROM_LOG_ADDR + 2);
    uint8_t i, c;
    RunLog e;

    if (n > RUNLOG_MAX) { printf("No run log saved.\r\n"); return; }
    printf("\r\n--- Run log : %u of %u decisions ---\r\n", (unsigned)n, (unsigned)total);
    printf("wall if raw > thr : thr L=%u F=%u R=%u\r\n",
           (unsigned)eeprom_read_byte(EEPROM_LOG_ADDR + 3) * 4U,
           (unsigned)eeprom_read_byte(EEPROM_LOG_ADDR + 4) * 4U,
           (unsigned)eeprom_read_byte(EEPROM_LOG_ADDR + 5) * 4U);
    printf("  #    x   y h  L F R  act       result  fl  trav%%   rawL  rawF  rawR\r\n");
    for (i = 0; i < n; i++)
    {
        eeprom_read_block((void *)&e, (const void *)(EEPROM_LOG_ADDR + 8 + (uint16_t)i * sizeof(RunLog)),
                          sizeof(RunLog));
        c = (uint8_t)(e.res & 0x0FU);
        printf("%3u  %3d %3d %c  %u %u %u  %-8s  %-6s  %c%c  %4u    %4u  %4u  %4u\r\n",
               (unsigned)i, (int)e.x, (int)e.y, "NESW"[e.hw & 3U],
               (unsigned)((e.hw >> 2) & 1U), (unsigned)((e.hw >> 3) & 1U), (unsigned)((e.hw >> 4) & 1U),
               ACT_NAME[(e.hw >> 5) & 3U], (c <= LOG_BUTTON) ? res_name[c] : "?",
               (e.res & LOG_F_LATCH) ? 'l' : '-', (e.res & LOG_F_FORCE) ? 'f' : '-',
               (unsigned)e.trav,
               (unsigned)e.sl * 4U, (unsigned)e.sf * 4U, (unsigned)e.sr * 4U);
    }
    printf("result: BLOCK = +1 cell, OPEN = +1 if trav>=50, FRONT = +1 if trav>=100, TURN, BUTTON\r\n");
    printf("fl: l = front stop latch forced F=1, f = forced straight after turn\r\n");
    printf("---------------------------------------\r\n");
}

/* ====================================================================
 * 우수법 탐색 주행
 * ====================================================================
 * 목표 칸에 도착해 멈췄으면 1, 버튼으로 멈췄으면 0 을 돌려준다.
 * 지도, 통과 기록, 로그는 주행마다 새로 시작한다.
 *
 * 한 번의 판단
 *  1. 센서를 읽는다. 멈춰 있으면 LW_READ_DELAY_MS 기다린 뒤 8샘플,
 *     달리는 중이면 기다리지 않고 4샘플로 읽는다.
 *  2. 전방 정지 래치가 서 있으면 전방을 벽으로 확정한다.
 *  3. Save_map() 으로 현재 칸에 벽을 기록하고 lw_decide() 로 동작을 고른다.
 *     회전 직후라면 전방이 열린 경우 직진으로 고정한다.
 *  4. 직진은 멈추지 않고 cruise_corrected() 로 한 칸을 간다. 결과에 따라 좌표를 갱신한다.
 *       한 칸 완주                 : +1
 *       우측 입구 중앙에서 정지    : 반 칸 이상 갔으면 +1
 *       전방 벽으로 정지           : 한 칸 이상 갔으면 +1
 *     회전은 lw_move() 로 멈춰서 하고 방향만 바꾼다.
 */
static uint8_t right_wall_run(void)
{
    uint8_t moving = 0;

    lw_front_stop = 0;
    lw_force_straight = 0;
    lw_at_opening = 0;
    lw_x = 0;
    lw_y = 0;
    lw_h = 0;
    memset(Maze, 0, sizeof(Maze));
    memset(MazePassed, 0, sizeof(MazePassed));
    run_log_n = 0;
    run_log_total = 0;

    for (;;)
    {
        LwAction a;
        uint8_t wl, wf, wr;
        unsigned int rl, rf, rr;   /* 센서 원값. 판정과 로그에 같이 쓴다 */
        uint8_t lflags = 0;
        RunLog *lg;
        uint8_t shift = moving ? SENSOR_AVG_SHIFT_RUN : SENSOR_AVG_SHIFT_STOP;

#if (LW_GOAL_X >= 0) && (LW_GOAL_Y >= 0)
        if (lw_x == LW_GOAL_X && lw_y == LW_GOAL_Y) return 1;
#endif
        if (btn_down(BTN1) || btn_down(BTN2)) return 0;

        if (!moving) delay_ms(LW_READ_DELAY_MS);
        rl = readSensorAvg(LEFT_SENSOR, shift);
        rf = readSensorAvg(FRONT_SENSOR, shift);
        rr = readSensorAvg(RIGHT_SENSOR, shift);
        wl = lw_is_wall(LEFT_SENSOR, rl);
        wf = lw_is_wall(FRONT_SENSOR, rf);
        wr = lw_is_wall(RIGHT_SENSOR, rr);

        if (lw_front_stop)
        {
            lw_front_stop = 0;
            wf = 1;
            lflags |= LOG_F_LATCH;
        }

        Save_map(wf, wr, wl, lw_h, lw_x, lw_y);

        a = lw_decide(wl, wf, wr);

        if (lw_force_straight)
        {
            lw_force_straight = 0;
            if (!wf) { a = LW_STRAIGHT; lflags |= LOG_F_FORCE; }
        }

#if LW_LOG
        printf("(%d,%d) h=%c L=%d F=%d R=%d -> %s\r\n",
               (int)lw_x, (int)lw_y, "NESW"[lw_h], (int)wl, (int)wf, (int)wr, ACT_NAME[a]);
#endif
        lg = log_begin(wl, wf, wr, a, rl, rf, rr, lflags);

        if (a == LW_STRAIGHT)
        {
            if (!moving)                          /* 정지 상태에서 새로 출발 */
            {
                vel_counter_high_L = 0;
                vel_counter_high_R = 0;
                motor_run_corrected(SPEED_FAST);
                moving = 1;
            }
            led_write(0x00);
            moving = cruise_corrected();
            if (!moving && motor_stopped_by_button()) { log_end(lg, LOG_BUTTON, lw_last_travel); return 0; }

            if (moving)
            {
                lw_advance();
                log_end(lg, LOG_BLOCK, lw_last_travel);
            }
            else if (lw_at_opening)
            {
                /* 우측 센서가 잠깐 끊겨 출발 직후에 입구로 오인하면 아직 출발 칸 안에서
                 * 멈춘다. 그래서 반 칸 이상 갔을 때만 다음 칸으로 친다. */
                if (lw_last_travel >= (uint16_t)(mm_to_steps(BLOCK_MM) / 2U)) lw_advance();
                log_end(lg, LOG_OPEN, lw_last_travel);
            }
            else if (lw_last_travel >= mm_to_steps(BLOCK_MM))
            {
                /* 입구를 잡아 목표가 칸 끝보다 늘어난 구간에서 전방 벽에 걸린 경우다.
                 * 이미 다음 칸에 들어와 있으므로 한 칸 전진으로 친다. */
                lw_advance();
                log_end(lg, LOG_FRONT, lw_last_travel);
            }
            else
            {
                log_end(lg, LOG_FRONT, lw_last_travel);
            }
        }
        else
        {
            moving = 0;         /* lw_move() 안의 motor_move() 가 연속주행을 멈춘다 */
            if (lw_move(a, wf, wr)) { log_end(lg, LOG_BUTTON, 0); return 0; }
            lw_update_pose(a);
            log_end(lg, LOG_TURN, 0);
            lw_force_straight = 1;
        }
    }
}

/* ====================================================================
 * 최단 경로 계산 : 등고선, flood fill
 * ====================================================================
 * EEPROM 의 지도에서 목표 칸을 0 으로 두고 BFS 로 이웃 칸에 1, 2, 3 ... 을 채운다.
 * 각 칸의 숫자는 그 칸에서 목표까지의 최소 칸 수다. 출발 칸에서 숫자가 1 씩
 * 줄어드는 이웃을 따라가면 최단 경로가 된다. 후보가 여럿이면 직진, 우, 좌, 뒤
 * 순서로 골라 회전을 줄인다. 결과는 "F3 R F2 L F1" 같은 명령열로 압축한다.
 *
 * 탐색 중 실제로 서 본 칸으로만 경로를 만든다. 가 보지 않은 칸은 벽 정보가 0 이라
 * 사방이 열린 것처럼 보이기 때문이다. */
#define SP_GOAL_X          (-1)  /* 0 이상이면 목표 칸 직접 지정. -1 이면 EEPROM 의 탐색 종료 칸 */
#define SP_GOAL_Y          (-1)
#define SP_START_OFFSET_MM 0U    /* 출발 자세의 모터 축에서 출발 칸 중앙까지 거리 */
#define SP_PAUSE_MS        100U  /* 명령 사이 정지 대기 */
#define SP_SEEK_MAX_MM     BLOCK_MM  /* 입구를 찾으며 더 갈 수 있는 최대 거리 */
#define SP_MAX_CMDS        64U
#define SP_INF             0xFFU

static uint8_t SpDist[MAZE_Y][MAZE_X];   /* 등고선 지도 */
static uint8_t sp_q[MAZE_X * MAZE_Y];    /* BFS 큐. 원소 = (iy << 4) | ix */

typedef struct { uint8_t act; uint8_t n; } SpCmd;   /* act = LwAction, n = 직진 칸 수 */
static SpCmd   sp_cmds[SP_MAX_CMDS];
static uint8_t sp_ncmd;
static uint8_t sp_blocks, sp_turns;
static int8_t  sp_gx, sp_gy;             /* 목표 칸 */

/* 배열 좌표 (ix,iy) 에서 d 방향 이웃으로 갈 수 있는가. 이웃이 배열 안이고, 서 본 칸이고,
 * 두 칸 어느 쪽에도 그 경계의 벽이 없어야 한다. 양쪽을 다 보므로 판정이 대칭이다. */
static uint8_t sp_can_move(int8_t ix, int8_t iy, uint8_t d)
{
    int8_t nx = (int8_t)(ix + LW_DX[d]);
    int8_t ny = (int8_t)(iy + LW_DY[d]);

    if (nx < 0 || nx >= (int8_t)MAZE_X || ny < 0 || ny >= (int8_t)MAZE_Y) return 0;
    if (!(Maze[ny][nx] & MAZE_VISITED)) return 0;
    if (Maze[iy][ix] & (uint8_t)(1U << d)) return 0;
    if (Maze[ny][nx] & (uint8_t)(1U << ((d + 2U) & 3U))) return 0;
    return 1;
}

/* 목표 칸 (gix,giy) 를 0 으로 두고 BFS 로 등고선 지도를 채운다. */
static void sp_flood(int8_t gix, int8_t giy)
{
    uint16_t head = 0, tail = 0;

    memset(SpDist, SP_INF, sizeof(SpDist));
    SpDist[giy][gix] = 0;
    sp_q[tail++] = (uint8_t)((giy << 4) | gix);

    while (head < tail)
    {
        uint8_t c = sp_q[head++];
        int8_t ix = (int8_t)(c & 0x0F), iy = (int8_t)(c >> 4);
        uint8_t d;

        for (d = 0; d < 4; d++)
        {
            int8_t nx, ny;
            if (!sp_can_move(ix, iy, d)) continue;
            nx = (int8_t)(ix + LW_DX[d]);
            ny = (int8_t)(iy + LW_DY[d]);
            if (SpDist[ny][nx] != SP_INF) continue;
            SpDist[ny][nx] = (uint8_t)(SpDist[iy][ix] + 1U);
            sp_q[tail++] = (uint8_t)((ny << 4) | nx);
        }
    }
}

/* 명령 하나를 추가한다. 직진이 이어지면 칸 수만 늘린다. 넘치면 0 */
static uint8_t sp_push(uint8_t act)
{
    if (act == LW_STRAIGHT && sp_ncmd && sp_cmds[sp_ncmd - 1].act == LW_STRAIGHT)
    {
        sp_cmds[sp_ncmd - 1].n++;
        return 1;
    }
    if (sp_ncmd >= SP_MAX_CMDS) return 0;
    sp_cmds[sp_ncmd].act = act;
    sp_cmds[sp_ncmd].n = (act == LW_STRAIGHT) ? 1U : 0U;
    sp_ncmd++;
    return 1;
}

/* EEPROM 에서 지도와 목표를 불러와 최단 경로 명령열을 만든다.
 * 0 성공, 1 지도나 목표 없음, 2 목표에 닿는 길 없음, 3 명령열 넘침 */
static uint8_t sp_plan(void)
{
    int8_t gx, gy, ix, iy;
    uint8_t h = 0;   /* 출발 방향은 탐색 때와 같은 북쪽 */

    eeprom_read_block((void *)Maze, (const void *)EEPROM_MAZE_ADDR, sizeof(Maze));
    sp_ncmd = 0;
    sp_blocks = 0;
    sp_turns = 0;

#if (SP_GOAL_X >= 0) && (SP_GOAL_Y >= 0)
    gx = SP_GOAL_X;
    gy = SP_GOAL_Y;
#else
    gx = (int8_t)eeprom_read_byte((const uint8_t *)EEPROM_GOAL_ADDR);
    gy = (int8_t)eeprom_read_byte((const uint8_t *)EEPROM_GOAL_ADDR + 1);
#endif
    sp_gx = gx;
    sp_gy = gy;

    ix = (int8_t)(gx + MAZE_OFFSET);
    iy = (int8_t)(gy + MAZE_OFFSET);
    if (ix < 0 || ix >= (int8_t)MAZE_X || iy < 0 || iy >= (int8_t)MAZE_Y) return 1;
    if (!(Maze[MAZE_OFFSET][MAZE_OFFSET] & MAZE_VISITED)) return 1;

    sp_flood(ix, iy);

    ix = MAZE_OFFSET;
    iy = MAZE_OFFSET;
    if (SpDist[iy][ix] == SP_INF) return 2;

    while (SpDist[iy][ix] != 0)
    {
        static const uint8_t pref[4] = { 0, 1, 3, 2 };   /* 직진, 우, 좌, 뒤 */
        uint8_t k, d = 0, found = 0, rel;

        for (k = 0; k < 4; k++)
        {
            d = (uint8_t)((h + pref[k]) & 3U);
            if (sp_can_move(ix, iy, d) &&
                SpDist[iy + LW_DY[d]][ix + LW_DX[d]] == (uint8_t)(SpDist[iy][ix] - 1U))
            {
                found = 1;
                break;
            }
        }
        if (!found) return 2;   /* BFS 가 맞다면 일어나지 않는다 */

        rel = (uint8_t)((d - h) & 3U);
        if (rel == 1U)      { if (!sp_push(LW_RIGHT)) return 3; sp_turns++; }
        else if (rel == 3U) { if (!sp_push(LW_LEFT))  return 3; sp_turns++; }
        else if (rel == 2U) { if (!sp_push(LW_UTURN)) return 3; sp_turns++; }
        h = d;

        if (!sp_push(LW_STRAIGHT)) return 3;
        sp_blocks++;
        ix = (int8_t)(ix + LW_DX[d]);
        iy = (int8_t)(iy + LW_DY[d]);
    }
    return 0;
}

/* 계획 결과를 출력한다. 명령열 다음에 print_map() 과 같은 칸 배치로 경로 그림을 찍는다.
 *   S 출발, G 목표, * 최단 경로, . 탐색했지만 경로 밖, 공백 미탐색 */
static void sp_print(uint8_t result)
{
    static uint8_t onpath[MAZE_Y][MAZE_X];
    int8_t x, y, ix = MAZE_OFFSET, iy = MAZE_OFFSET;
    uint8_t i, j, h = 0;

    if (result == 1) { printf("No map or goal saved. Run Mode4 first.\r\n"); return; }
    if (result == 2) { printf("Goal (%d,%d) not reachable in explored area.\r\n", (int)sp_gx, (int)sp_gy); return; }
    if (result == 3) { printf("Path too long (SP_MAX_CMDS).\r\n"); return; }

    printf("\r\n--- Shortest path ---\r\n");
    printf("start (0,0) -> goal (%d,%d) : %u blocks, %u turns\r\n",
           (int)sp_gx, (int)sp_gy, (unsigned)sp_blocks, (unsigned)sp_turns);
    for (i = 0; i < sp_ncmd; i++)
    {
        switch (sp_cmds[i].act)
        {
            case LW_STRAIGHT: printf("F%u ", (unsigned)sp_cmds[i].n); break;
            case LW_RIGHT:    printf("R ");  break;
            case LW_LEFT:     printf("L ");  break;
            default:          printf("U ");  break;
        }
    }
    printf("\r\n");

    /* 명령열을 다시 따라가며 경로 칸을 표시한다 */
    memset(onpath, 0, sizeof(onpath));
    onpath[iy][ix] = 1;
    for (i = 0; i < sp_ncmd; i++)
    {
        if (sp_cmds[i].act == LW_RIGHT)      h = (uint8_t)((h + 1U) & 3U);
        else if (sp_cmds[i].act == LW_LEFT)  h = (uint8_t)((h + 3U) & 3U);
        else if (sp_cmds[i].act == LW_UTURN) h = (uint8_t)((h + 2U) & 3U);
        else
        {
            for (j = 0; j < sp_cmds[i].n; j++)
            {
                ix = (int8_t)(ix + LW_DX[h]);
                iy = (int8_t)(iy + LW_DY[h]);
                onpath[iy][ix] = 1;
            }
        }
    }

    for (y = (int8_t)(MAZE_Y - 1); y >= 0; y--)
    {
        printf("y=%2d: ", (int)y - MAZE_OFFSET);
        for (x = 0; x < (int8_t)MAZE_X; x++)
        {
            char c = ' ';
            if (Maze[y][x] & MAZE_VISITED) c = '.';
            if (onpath[y][x]) c = '*';
            if (x == MAZE_OFFSET && y == MAZE_OFFSET) c = 'S';
            if (x == (int8_t)(sp_gx + MAZE_OFFSET) && y == (int8_t)(sp_gy + MAZE_OFFSET)) c = 'G';
            printf("%c ", c);
        }
        printf("\r\n");
    }
    printf("---------------------\r\n");
}

/* ====================================================================
 * 최단 경로 주행
 * ==================================================================== */

/* 정지 상태에서 회전 직전에 도는 쪽을 확인한다. 직진 없이 회전이 이어질 때만 쓴다.
 * 도는 쪽이 이미 열려 있으면 바로 리턴한다. 아직 벽이면 천천히 더 가면서 벽에서
 * 열림으로 바뀌는 모서리를 잡고, lw_approach_steps() 만큼 더 간 입구 중앙에서 멈춘다.
 * SP_SEEK_MAX_MM 안에 입구가 없거나 전방 벽이 잡히면 그 자리에서 멈춘다.
 * 버튼으로 멈췄으면 1 */
static uint8_t sp_seek_opening(uint8_t act)
{
    uint8_t  si = (act == LW_LEFT) ? LEFT_SENSOR : RIGHT_SENSOR;
    uint16_t limit = mm_to_steps(SP_SEEK_MAX_MM);
    uint16_t start, last, travelled;
    uint16_t stop_at = 0, edge_at = 0;
    uint8_t  open_n = 0;

    if (!lw_is_wall(si, readSensorAvg(si, SENSOR_AVG_SHIFT_STOP)))
        return 0;

    led_write(0x0F);                               /* 입구 찾는 중 */
    vel_counter_high_L = 0;
    vel_counter_high_R = 0;
    motor_run_corrected(SPEED_TURN);
    start = motor_count(1);
    last = (uint16_t)millis();

    for (;;)
    {
        if (!motor_busy()) return motor_stopped_by_button();
        travelled = (uint16_t)(motor_count(1) - start);
        if (travelled >= (stop_at ? stop_at : limit)) break;

        if ((uint16_t)((uint16_t)millis() - last) >= CONTROL_MS)
        {
            last = (uint16_t)millis();
            adjustmouse();
            apply_correction();

            if (front_obstacle()) break;

            if (!stop_at)
            {
                if (side_wall_now(si))
                {
                    open_n = 0;
                }
                else
                {
                    if (!open_n) edge_at = travelled;
                    if (++open_n >= EDGE_CONFIRM)
                        stop_at = (uint16_t)(edge_at + lw_approach_steps());
                }
            }
        }
    }
    motor_stop();
    led_write(0x00);
    delay_ms(SP_PAUSE_MS);
    return 0;
}

/* 회전 직전의 직진. 거리만으로 가면 미끄러짐 오차가 쌓여 회전 위치가 어긋나므로,
 * 달리면서 도는 쪽 센서를 감시해 실제 입구에서 멈춘다.
 *  - 벽을 본 뒤 열림이 EDGE_CONFIRM 번 이어지면 모서리로 보고,
 *    모서리 + lw_approach_steps() 인 입구 중앙에서 멈춘다.
 *  - 회전 칸의 모서리는 planned - approach 근처에 있어야 하므로, 그보다 반 칸 이상
 *    앞에서 잡힌 모서리는 앞 칸 갈림길로 보고 무시한다.
 *  - 회전 칸 앞이 이미 열려 있어 모서리를 못 잡으면, 계획 거리에 도착했을 때
 *    도는 쪽이 열려 있으면 거기서 멈춘다.
 *  - planned + SP_SEEK_MAX_MM 까지 가거나 전방 벽이 잡히면 멈춘다.
 * 버튼으로 멈췄으면 1 */
static uint8_t sp_drive_to_turn(uint16_t planned, uint8_t act)
{
    uint8_t  si       = (act == LW_LEFT) ? LEFT_SENSOR : RIGHT_SENSOR;
    uint16_t approach = lw_approach_steps();
    uint16_t half     = (uint16_t)(mm_to_steps(BLOCK_MM) / 2U);
    uint16_t win_from = (planned > (uint16_t)(approach + half)) ? (uint16_t)(planned - approach - half) : 0U;
    uint16_t limit    = (uint16_t)(planned + mm_to_steps(SP_SEEK_MAX_MM));
    uint16_t start, last, travelled;
    uint16_t stop_at = 0, edge_at = 0;
    uint8_t  armed = 0, open_n = 0;

    vel_counter_high_L = 0;
    vel_counter_high_R = 0;
    motor_run_corrected(SPEED_FAST);
    start = motor_count(1);
    last = (uint16_t)millis();

    for (;;)
    {
        if (!motor_busy()) return motor_stopped_by_button();
        travelled = (uint16_t)(motor_count(1) - start);
        if (travelled >= (stop_at ? stop_at : limit)) break;

        if ((uint16_t)((uint16_t)millis() - last) >= CONTROL_MS)
        {
            last = (uint16_t)millis();
            adjustmouse();
            apply_correction();

            if (front_obstacle()) break;

            if (!stop_at)
            {
                if (side_wall_now(si))
                {
                    armed = 1;
                    open_n = 0;
                }
                else
                {
                    if (!open_n) edge_at = travelled;
                    if (open_n < 255U) open_n++;
                    if (open_n >= EDGE_CONFIRM)
                    {
                        if (armed && edge_at >= win_from)
                            stop_at = (uint16_t)(edge_at + approach);
                        else if (travelled >= planned)
                            stop_at = travelled;
                    }
                }
            }
        }
    }
    motor_stop();
    led_write(0x00);
    return 0;
}

/* 명령열대로 주행한다. 끝까지 갔으면 1, 버튼으로 멈췄으면 0.
 *  직진 다음이 좌/우회전 : sp_drive_to_turn() 으로 실제 입구에서 멈춘다
 *  그 밖의 직진          : drive_corrected() 로 N 칸을 한 번에, 전방 벽 조기 정지 포함
 *  직진 없이 이어지는 회전 : sp_seek_opening() 으로 도는 쪽이 열렸는지 먼저 확인
 *  회전 자체는 탐색과 같은 제자리 회전이고, 유턴은 우회전 두 번이다. */
static uint8_t sp_run(void)
{
    uint16_t block = mm_to_steps(BLOCK_MM);
    uint16_t offset = mm_to_steps(SP_START_OFFSET_MM);
    uint8_t i;
    uint8_t aligned = 0;   /* 직전 직진이 이미 회전 위치에 맞춰 멈췄으면 1 */

    /* 첫 명령이 회전이면 출발 칸 중앙까지 먼저 간다. 직진이면 첫 직진에 더한다. */
    if (offset && sp_ncmd && sp_cmds[0].act != LW_STRAIGHT)
    {
        if (drive_corrected(offset, 1)) return 0;
        offset = 0;
        delay_ms(SP_PAUSE_MS);
    }

    for (i = 0; i < sp_ncmd; i++)
    {
        if (btn_down(BTN1) || btn_down(BTN2)) return 0;

        if (sp_cmds[i].act == LW_STRAIGHT)
        {
            uint16_t steps = (uint16_t)(block * sp_cmds[i].n + offset);
            uint8_t next = (uint8_t)(((uint8_t)(i + 1U) < sp_ncmd) ? sp_cmds[i + 1].act : LW_STRAIGHT);
            offset = 0;
            led_write(0x00);
            lw_front_stop = 0;
            if (next == LW_LEFT || next == LW_RIGHT)
            {
                if (sp_drive_to_turn(steps, next)) return 0;
                aligned = 1;
            }
            else
            {
                if (drive_corrected(steps, 1)) return 0;
            }
            lw_front_stop = 0;   /* 최단 주행에는 판단 단계가 없어 래치를 쓰지 않는다 */
        }
        else
        {
            if (!aligned && (sp_cmds[i].act == LW_LEFT || sp_cmds[i].act == LW_RIGHT))
            {
                if (sp_seek_opening(sp_cmds[i].act)) return 0;
            }
            aligned = 0;
            if (sp_cmds[i].act == LW_LEFT)
            {
                led_write(0x04);
                Direction(LEFT);
            }
            else if (sp_cmds[i].act == LW_RIGHT)
            {
                led_write(0x08);
                Direction(RIGHT);
            }
            else
            {
                led_write(0x0C);
                Direction(RIGHT);
                if (motor_stopped_by_button()) return 0;
                delay_ms(LW_SETTLE_MS);
                Direction(RIGHT);
            }
            if (motor_stopped_by_button()) return 0;
            led_write(0x00);
        }
        delay_ms(SP_PAUSE_MS);
    }
    return 1;
}

/* ====================================================================
 * main
 * ==================================================================== */

/* 모드 실행에 쓴 SW2 를 아직 누르고 있으면 motor_poll_stop() 이 모터를 바로 세우므로,
 * 모터를 움직이기 전에 손을 뗄 때까지 기다린다. */
static void wait_buttons_released(void)
{
    while (btn_down(BTN1) || btn_down(BTN2)) { }
}

int main(void)
{
    cli();
    InitializeSensor();
    InitializeStepMotor();  /* JTAG 해제 + Timer0 1ms 시계 + 모터 초기화 */
    InitializeLED();
    InitializeSwitch();
    UART1_Init();
    stdout = &uart_stdout;

    mode = 0;
    LED_ON(LED1);

    sei();

    while (1)
    {
        if (SW1() == TRUE)                 /* 모드 변경 */
        {
            mode++;
            mode %= 8;
            LED_OFF(LED1 | LED2 | LED3 | LED4);
            switch (mode)
            {
                case 0: LED_ON(LED1); break;
                case 1: LED_ON(LED2); break;
                case 2: LED_ON(LED3); break;
                case 3: LED_ON(LED4); break;
                case 4: led_write(0x0A); break;   /* LED2 + LED4 */
                case 5: led_write(0x05); break;   /* LED1 + LED3 */
                case 6: led_write(0x06); break;   /* LED2 + LED3 */
                case 7: led_write(0x09); break;   /* LED1 + LED4 */
            }
        }
        if (SW2() == TRUE)                 /* 모드 실행 */
        {
            switch (mode)
            {
                case 0:
                    /* 모드1 : 가감속 직진 시험 */
                    wait_buttons_released();
                    Acceleration(ACCEL);
                    Acceleration(NOACCEL);
                    Acceleration(NOACCEL);
                    Acceleration(NOACCEL);
                    Acceleration(DEACCEL);
                    break;
                case 1:
                {
                    /* 모드2 : SW2 를 누르고 있는 동안 센서값 출력.
                     * 벽이 보이면 LED1 좌, LED2 전방, LED3 우 */
                    while (btn_down(BTN2))
                    {
                        unsigned int f = readSensorAvg(FRONT_SENSOR, SENSOR_AVG_SHIFT_RUN);
                        unsigned int l = readSensorAvg(LEFT_SENSOR, SENSOR_AVG_SHIFT_RUN);
                        unsigned int r = readSensorAvg(RIGHT_SENSOR, SENSOR_AVG_SHIFT_RUN);
                        uint8_t wall_mask = 0;
                        if (l > WALL_TH_LEFT)  wall_mask |= 0x01;
                        if (f > WALL_TH_FRONT) wall_mask |= 0x02;
                        if (r > WALL_TH_RIGHT) wall_mask |= 0x04;
                        led_write(wall_mask);
                        printf("centre : %d          left : %d          right : %d\r\n",
                               (int)f, (int)l, (int)r);
                    }
                    led_write((uint8_t)(1u << mode));
                    break;
                }
                case 2:
                    /* 모드3 : 기준값 측정. SW2 를 누를 때마다 한 단계씩
                     *  1. 전방 벽 앞   2. 좌측 벽 옆   3. 우측 벽 옆   4. 통로 중앙 */
                    LED_OFF(LED1 | LED2 | LED3 | LED4);
                    while (!SW2());
                    StandardSensor[FRONT_SENSOR] = readSensorAvg(FRONT_SENSOR, SENSOR_AVG_SHIFT_STOP);
                    LED_ON(LED1);
                    while (!SW2());
                    StandardSensor[LEFT_SENSOR] = readSensorAvg(LEFT_SENSOR, SENSOR_AVG_SHIFT_STOP);
                    LED_ON(LED2);
                    while (!SW2());
                    StandardSensor[RIGHT_SENSOR] = readSensorAvg(RIGHT_SENSOR, SENSOR_AVG_SHIFT_STOP);
                    LED_ON(LED3);
                    while (!SW2());
                    CenterStandardSensor[LEFT_SENSOR] = readSensorAvg(LEFT_SENSOR, SENSOR_AVG_SHIFT_STOP);
                    CenterStandardSensor[RIGHT_SENSOR] = readSensorAvg(RIGHT_SENSOR, SENSOR_AVG_SHIFT_STOP);
                    LED_ON(LED4);
                    LED_OFF(LED1 | LED2 | LED3 | LED4);
                    LED_ON(LED3);

                    /* 측정값이 너무 작으면 실패로 보고 주행 모드를 막는다 */
                    calibrated = (StandardSensor[FRONT_SENSOR] >= SENSOR_MIN_VALID &&
                                  StandardSensor[LEFT_SENSOR]  >= SENSOR_MIN_VALID &&
                                  StandardSensor[RIGHT_SENSOR] >= SENSOR_MIN_VALID &&
                                  CenterStandardSensor[LEFT_SENSOR]  >= SENSOR_MIN_VALID &&
                                  CenterStandardSensor[RIGHT_SENSOR] >= SENSOR_MIN_VALID) ? 1 : 0;
                    printf(calibrated ? "Calibration OK.\r\n" : "Calibration INVALID, repeat Mode3.\r\n");
                    if (calibrated)
                    {
                        led_blink(0x0F, 3, 150, 150);
                        LED_ON(LED3);
                    }
                    else
                    {
                        led_blink(0x0F, 1, 600, 0);
                    }
                    break;
                case 3:
                {
                    /* 모드4 : 우수법 탐색 주행 */
                    if (!calibrated)
                    {
                        printf("Run Mode3 calibration first.\r\n");
                        led_blink(0x08, 4, 100, 100);   /* UART 없이도 알 수 있게 LED4 점멸 */
                        LED_ON(LED4);
                        break;
                    }
                    wait_buttons_released();

                    if (right_wall_run())
                    {
                        motor_release();
                        printf("GOAL: (%d,%d)\r\n", (int)lw_x, (int)lw_y);
                        led_blink(0x0F, 5, 150, 150);
                    }
                    else
                    {
                        motor_release();
                        printf("STOP: button pressed at (%d,%d).\r\n", (int)lw_x, (int)lw_y);
                    }
                    /* 멈춘 칸이 최단 경로의 목표가 된다 */
                    save_map_to_eeprom();
                    save_goal_to_eeprom(lw_x, lw_y);
                    save_log_to_eeprom();
                    led_write((uint8_t)(1u << mode));
                    break;
                }
                case 4:
                    /* 모드5 : 저장된 지도, 목표, 주행 로그 출력 */
                    wait_buttons_released();
                    load_and_print_map();
                    load_and_print_log();
                    led_write(0x0A);
                    break;
                case 5:
                    /* 모드6 : 지도와 로그 초기화 */
                    wait_buttons_released();
                    clear_map();
                    clear_log_eeprom();
                    printf("Map cleared.\r\n");
                    led_blink(0x05, 3, 150, 150);
                    led_write(0x05);
                    break;
                case 6:
                {
                    /* 모드7 : 최단 경로 계산 결과와 지도 출력 */
                    uint8_t r;
                    wait_buttons_released();
                    r = sp_plan();
                    if (r == 0) print_map();
                    sp_print(r);
                    if (r == 0) led_blink(0x06, 3, 150, 150);
                    else        led_blink(0x0F, 1, 600, 0);
                    led_write(0x06);
                    break;
                }
                case 7:
                {
                    /* 모드8 : 최단 경로 주행. 매번 EEPROM 에서 다시 계산하므로 모드7 을
                     * 먼저 실행할 필요는 없다. 모드4 와 같은 자세로 출발 칸에 놓는다. */
                    uint8_t r;
                    if (!calibrated)
                    {
                        printf("Run Mode3 calibration first.\r\n");
                        led_blink(0x08, 4, 100, 100);
                        led_write(0x09);
                        break;
                    }
                    wait_buttons_released();
                    r = sp_plan();
                    if (r != 0)
                    {
                        sp_print(r);
                        led_blink(0x0F, 1, 600, 0);
                        led_write(0x09);
                        break;
                    }
                    if (sp_run())
                    {
                        motor_release();
                        printf("SHORTEST RUN GOAL: (%d,%d)\r\n", (int)sp_gx, (int)sp_gy);
                        led_blink(0x0F, 5, 150, 150);
                    }
                    else
                    {
                        motor_release();
                        printf("SHORTEST RUN STOP: button pressed.\r\n");
                    }
                    led_write(0x09);
                    break;
                }
            }
        }
    }
}

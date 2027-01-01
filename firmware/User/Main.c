
#include "debug.h"
#include "ch32f10x.h"

#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>

/* =========================================================
   1. PCA9685 配置
   ========================================================= */

#define PCA9685_ADDR       0x40

#define PCA9685_MODE1      0x00
#define PCA9685_MODE2      0x01
#define PCA9685_PRESCALE   0xFE
#define PCA9685_LED0_ON_L  0x06

#define PCA9685_FREQ       50

/* 软件I2C引脚 */
#define I2C_SCL_PORT       GPIOB
#define I2C_SCL_PIN        GPIO_Pin_6

#define I2C_SDA_PORT       GPIOB
#define I2C_SDA_PIN        GPIO_Pin_7

/* 舵机通道 */
#define ARM_CH             0
#define BASE_CH            1
#define FOREARM_CH         2
#define CLAW_CH            3

/* =========================================================
   2. 舵机角度设置
   ========================================================= */

/* BASE */
#define BASE_MIN_ANGLE       0.0f
#define BASE_MAX_ANGLE       180.0f
#define BASE_HOME_ANGLE      90.0f

/* ARM */
#define ARM_MIN_ANGLE        100.0f
#define ARM_MAX_ANGLE        150.0f
#define ARM_HOME_ANGLE       100.0f

/* FOREARM */
#define FOREARM_MIN_ANGLE    0.0f
#define FOREARM_MAX_ANGLE    180.0f
#define FOREARM_HOME_ANGLE   120.0f

/* CLAW */
#define CLAW_MIN_ANGLE       115.0f
#define CLAW_MAX_ANGLE       135.0f

#define CLAW_OPEN_ANGLE      75.0f
#define CLAW_CLOSE_ANGLE     65.0f

/* =========================================================
   3. 放置位置
   ========================================================= */

/*
   注意：
   下面只是示例值。
   PLACE必须根据真实放置位置重新标定。
*/

#define PLACE_BASE_ANGLE      150.0f
#define PLACE_ARM_ANGLE       130.0f
#define PLACE_FOREARM_ANGLE   100.0f

/* =========================================================
   4. 平滑运动参数
   ========================================================= */

#define BASE_STEP       0.8f
#define ARM_STEP        0.5f
#define FOREARM_STEP    0.5f
#define CLAW_STEP       1.0f

#define UPDATE_PERIOD_MS  20

#define GRAB_WAIT_TICKS    25
#define RELEASE_WAIT_TICKS 25

static float ClampAngle(
    float value,
    float min_value,
    float max_value
);

/* =========================================================
   5. 软件I2C
   ========================================================= */

#define I2C_DELAY() Delay_Us(5)

static void I2C_SCL(uint8_t state)
{
    if (state)
        GPIO_SetBits(I2C_SCL_PORT, I2C_SCL_PIN);
    else
        GPIO_ResetBits(I2C_SCL_PORT, I2C_SCL_PIN);
}

static void I2C_SDA(uint8_t state)
{
    if (state)
        GPIO_SetBits(I2C_SDA_PORT, I2C_SDA_PIN);
    else
        GPIO_ResetBits(I2C_SDA_PORT, I2C_SDA_PIN);
}

static void SoftI2C_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};

    RCC_APB2PeriphClockCmd(
        RCC_APB2Periph_GPIOB,
        ENABLE
    );

    GPIO_InitStructure.GPIO_Pin =
        I2C_SCL_PIN | I2C_SDA_PIN;

    GPIO_InitStructure.GPIO_Mode =
        GPIO_Mode_Out_OD;

    GPIO_InitStructure.GPIO_Speed =
        GPIO_Speed_50MHz;

    GPIO_Init(GPIOB, &GPIO_InitStructure);

    I2C_SCL(1);
    I2C_SDA(1);
}

static void I2C_Start(void)
{
    I2C_SDA(1);
    I2C_SCL(1);
    I2C_DELAY();

    I2C_SDA(0);
    I2C_DELAY();

    I2C_SCL(0);
}

static void I2C_Stop(void)
{
    I2C_SDA(0);
    I2C_SCL(1);
    I2C_DELAY();

    I2C_SDA(1);
    I2C_DELAY();
}

static uint8_t I2C_WaitAck(void)
{
    uint8_t timeout = 0;

    I2C_SDA(1);
    I2C_SCL(1);
    I2C_DELAY();

    while (GPIO_ReadInputDataBit(
        I2C_SDA_PORT,
        I2C_SDA_PIN
    ))
    {
        timeout++;

        if (timeout > 100)
        {
            I2C_SCL(0);
            return 0;
        }
    }

    I2C_SCL(0);

    return 1;
}

static uint8_t I2C_WriteByte(uint8_t data)
{
    uint8_t i;

    for (i = 0; i < 8; i++)
    {
        I2C_SDA((data & 0x80) ? 1 : 0);

        I2C_SCL(1);
        I2C_DELAY();

        I2C_SCL(0);
        I2C_DELAY();

        data <<= 1;
    }

    return I2C_WaitAck();
}

/* =========================================================
   6. PCA9685
   ========================================================= */

static uint8_t PCA9685_WriteReg(
    uint8_t reg,
    uint8_t data
)
{
    uint8_t ack = 1;

    I2C_Start();

    ack &= I2C_WriteByte(
        PCA9685_ADDR << 1
    );

    ack &= I2C_WriteByte(reg);

    ack &= I2C_WriteByte(data);

    I2C_Stop();

    return ack;
}

static void PCA9685_Init(void)
{
    uint8_t prescale;

    prescale =
        (uint8_t)(25000000.0f /
        (4096.0f * PCA9685_FREQ) - 1.0f);

    PCA9685_WriteReg(PCA9685_MODE1, 0x10);

    PCA9685_WriteReg(
        PCA9685_PRESCALE,
        prescale
    );

    PCA9685_WriteReg(PCA9685_MODE2, 0x04);

    PCA9685_WriteReg(PCA9685_MODE1, 0x20);

    Delay_Ms(10);
}

static void PCA9685_SetPWM(
    uint8_t channel,
    uint16_t on,
    uint16_t off
)
{
    uint8_t reg =
        PCA9685_LED0_ON_L + 4 * channel;

    PCA9685_WriteReg(reg, on & 0xFF);
    PCA9685_WriteReg(reg + 1, on >> 8);
    PCA9685_WriteReg(reg + 2, off & 0xFF);
    PCA9685_WriteReg(reg + 3, off >> 8);
}

/* =========================================================
   7. 舵机角度控制
   ========================================================= */

static void Servo_SetChannelAngle(
    uint8_t channel,
    float angle
)
{
    uint16_t pulse_us;
    uint16_t off_count;

    angle = ClampAngle(
        angle,
        0.0f,
        180.0f
    );

    /*
       500us ~ 2500us
       对应 0 ~ 180度

       实际舵机需要根据型号校准。
    */

    pulse_us = (uint16_t)(
        500.0f + angle * 2000.0f / 180.0f
    );

    off_count = (uint16_t)(
        (uint32_t)pulse_us * 4096U / 20000U
    );

    PCA9685_SetPWM(
        channel,
        0,
        off_count
    );
}

/* =========================================================
   8. 串口 USART1
   ========================================================= */

#define RX_BUFFER_SIZE 128

static volatile uint8_t rx_buffer[RX_BUFFER_SIZE];

static volatile uint8_t rx_write = 0;
static volatile uint8_t rx_read = 0;

static char command_buffer[RX_BUFFER_SIZE];

void UART1_SendStr(const char *str)
{
    while (*str)
    {
        while (
            USART_GetFlagStatus(
                USART1,
                USART_FLAG_TXE
            ) == RESET
        );

        USART_SendData(
            USART1,
            (uint8_t)*str
        );

        str++;
    }
}

static void UART1_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};

    USART_InitTypeDef USART_InitStructure = {0};

    NVIC_InitTypeDef NVIC_InitStructure = {0};

    RCC_APB2PeriphClockCmd(
        RCC_APB2Periph_GPIOA |
        RCC_APB2Periph_USART1,
        ENABLE
    );

    /* PA9 TX */

    GPIO_InitStructure.GPIO_Pin =
        GPIO_Pin_9;

    GPIO_InitStructure.GPIO_Mode =
        GPIO_Mode_AF_PP;

    GPIO_InitStructure.GPIO_Speed =
        GPIO_Speed_50MHz;

    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* PA10 RX */

    GPIO_InitStructure.GPIO_Pin =
        GPIO_Pin_10;

    GPIO_InitStructure.GPIO_Mode =
        GPIO_Mode_IN_FLOATING;

    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate =
        115200;

    USART_InitStructure.USART_WordLength =
        USART_WordLength_8b;

    USART_InitStructure.USART_StopBits =
        USART_StopBits_1;

    USART_InitStructure.USART_Parity =
        USART_Parity_No;

    USART_InitStructure.USART_HardwareFlowControl =
        USART_HardwareFlowControl_None;

    USART_InitStructure.USART_Mode =
        USART_Mode_Rx | USART_Mode_Tx;

    USART_Init(
        USART1,
        &USART_InitStructure
    );

    USART_ITConfig(
        USART1,
        USART_IT_RXNE,
        ENABLE
    );

    NVIC_InitStructure.NVIC_IRQChannel =
        USART1_IRQn;

    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority =
        1;

    NVIC_InitStructure.NVIC_IRQChannelSubPriority =
        1;

    NVIC_InitStructure.NVIC_IRQChannelCmd =
        ENABLE;

    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART1, ENABLE);
}

void USART1_IRQHandler(void)
{
    if (
        USART_GetITStatus(
            USART1,
            USART_IT_RXNE
        ) != RESET
    )
    {
        uint8_t ch =
            (uint8_t)USART_ReceiveData(USART1);

        uint8_t next =
            (rx_write + 1) % RX_BUFFER_SIZE;

        if (next != rx_read)
        {
            rx_buffer[rx_write] = ch;
            rx_write = next;
        }

        USART_ClearITPendingBit(
            USART1,
            USART_IT_RXNE
        );
    }
}

/* =========================================================
   9. 自动运动状态机
   ========================================================= */

typedef enum
{
    CYCLE_IDLE = 0,
    CYCLE_MOVE_TARGET,
    CYCLE_CLOSE,
    CYCLE_MOVE_PLACE,
    CYCLE_RELEASE,
    CYCLE_RETURN_HOME,
    CYCLE_FINISH
} CycleState;

static CycleState cycle_state = CYCLE_IDLE;

static uint8_t auto_mode = 0;
static uint8_t cycle_busy = 0;

static uint16_t wait_counter = 0;

/* 当前角度 */

static float base_now = BASE_HOME_ANGLE;
static float arm_now = ARM_HOME_ANGLE;
static float forearm_now = FOREARM_HOME_ANGLE;
static float claw_now = CLAW_OPEN_ANGLE;

/* 目标角度 */

static float base_target = BASE_HOME_ANGLE;
static float arm_target = ARM_HOME_ANGLE;
static float forearm_target = FOREARM_HOME_ANGLE;
static float claw_target = CLAW_OPEN_ANGLE;

/* =========================================================
   10. 角度辅助函数
   ========================================================= */

static float ClampAngle(
    float value,
    float min_value,
    float max_value
)
{
    if (value < min_value)
        return min_value;

    if (value > max_value)
        return max_value;

    return value;
}

static float MoveToward(
    float current,
    float target,
    float step
)
{
    float diff = target - current;

    if (diff > step)
        return current + step;

    if (diff < -step)
        return current - step;

    return target;
}

static uint8_t PositionReached(void)
{
    if (fabsf(base_now - base_target) > 0.5f)
        return 0;

    if (fabsf(arm_now - arm_target) > 0.5f)
        return 0;

    if (fabsf(forearm_now - forearm_target) > 0.5f)
        return 0;

    return 1;
}

static void SetArmTarget(
    float base,
    float arm,
    float forearm
)
{
    base_target = ClampAngle(
        base,
        BASE_MIN_ANGLE,
        BASE_MAX_ANGLE
    );

    arm_target = ClampAngle(
        arm,
        ARM_MIN_ANGLE,
        ARM_MAX_ANGLE
    );

    forearm_target = ClampAngle(
        forearm,
        FOREARM_MIN_ANGLE,
        FOREARM_MAX_ANGLE
    );
}

/* =========================================================
   11. 开始抓取流程
   ========================================================= */

static void StartGrabCycle(void)
{
    if (cycle_busy)
        return;

    cycle_busy = 1;

    cycle_state = CYCLE_MOVE_TARGET;

    wait_counter = 0;

    UART1_SendStr("MOVING_TO_TARGET\r\n");
}

static uint8_t ParseFloat(char *str, float *value)
{
    int integer_part = 0;
    int decimal_part = 0;
    int decimal_divisor = 1;
    int sign = 1;
    uint8_t has_digit = 0;

    if (str == NULL || value == NULL)
        return 0;

    if (*str == '-')
    {
        sign = -1;
        str++;
    }
    else if (*str == '+')
    {
        str++;
    }

    while (*str >= '0' && *str <= '9')
    {
        integer_part = integer_part * 10 + (*str - '0');
        str++;
        has_digit = 1;
    }

    if (*str == '.')
    {
        str++;

        while (*str >= '0' && *str <= '9')
        {
            if (decimal_divisor < 1000000)
            {
                decimal_part = decimal_part * 10 + (*str - '0');
                decimal_divisor *= 10;
            }

            str++;
            has_digit = 1;
        }
    }

    if (!has_digit)
        return 0;

    *value = sign * (
        (float)integer_part +
        (float)decimal_part / (float)decimal_divisor
    );

    return 1;
}
/* =========================================================
   12. POS绝对角度解析
   ========================================================= */

static void HandlePOS(char *command)
{
    float base = 0.0f;
    float arm = 0.0f;
    float forearm = 0.0f;

    char *p;
    char *comma1;
    char *comma2;

    if (strncmp(command, "POS:", 4) != 0)
    {
        UART1_SendStr("ERR:POS_PREFIX\r\n");
        return;
    }

    p = command + 4;

    /* 找到两个逗号 */
    comma1 = strchr(p, ',');
    if (comma1 == NULL)
    {
        UART1_SendStr("ERR:POS_PARSE1\r\n");
        return;
    }

    comma2 = strchr(comma1 + 1, ',');
    if (comma2 == NULL)
    {
        UART1_SendStr("ERR:POS_PARSE2\r\n");
        return;
    }

    /* 分割三个字符串 */
    *comma1 = '\0';
    *comma2 = '\0';

    if (!ParseFloat(p, &base) ||
        !ParseFloat(comma1 + 1, &arm) ||
        !ParseFloat(comma2 + 1, &forearm))
    {
        UART1_SendStr("ERR:POS_PARSE3\r\n");
        return;
    }

    /* 检查角度范围 */
    if (base < BASE_MIN_ANGLE || base > BASE_MAX_ANGLE ||
        arm < ARM_MIN_ANGLE || arm > ARM_MAX_ANGLE ||
        forearm < FOREARM_MIN_ANGLE ||
        forearm > FOREARM_MAX_ANGLE)
    {
        UART1_SendStr("ERR:POS_RANGE\r\n");
        return;
    }

    /* 保存目标角度 */
    base_target = base;
    arm_target = arm;
    forearm_target = forearm;

    UART1_SendStr("OK:POS\r\n");

    if (auto_mode == 1 && cycle_state == CYCLE_IDLE)
    {
        StartGrabCycle();
    }
}
/* =========================================================
   13. 命令处理
   ========================================================= */

static void HandleCommand(char *line)
{
    if (strcmp(line, "PING") == 0)
    {
        UART1_SendStr("PONG\r\n");
    }

    else if (strcmp(line, "AUTO:1") == 0)
    {
        auto_mode = 1;

        UART1_SendStr("OK:AUTO1\r\n");
    }

    else if (strcmp(line, "AUTO:0") == 0)
    {
        auto_mode = 0;

        if (cycle_busy)
        {
            cycle_busy = 0;

            cycle_state = CYCLE_IDLE;

            base_target = base_now;
            arm_target = arm_now;
            forearm_target = forearm_now;
            claw_target = claw_now;
        }

        UART1_SendStr("OK:AUTO0\r\n");
    }

    else if (strcmp(line, "HOME") == 0)
    {
        if (!cycle_busy)
        {
            SetArmTarget(
                BASE_HOME_ANGLE,
                ARM_HOME_ANGLE,
                FOREARM_HOME_ANGLE
            );

            claw_target = CLAW_OPEN_ANGLE;

            UART1_SendStr("OK:HOME\r\n");
        }
        else
        {
            UART1_SendStr("ERR:BUSY\r\n");
        }
    }

    else if (strncmp(line, "POS:", 4) == 0)
    {
        HandlePOS(line);
    }
}

/* =========================================================
   14. 串口接收处理
   ========================================================= */

static void UART1_Process(void)
{
    uint8_t ch;

    while (rx_read != rx_write)
    {
        ch = rx_buffer[rx_read];

        rx_read =
            (rx_read + 1) % RX_BUFFER_SIZE;

        if (ch == '\r')
            continue;

        if (ch == '\n')
        {
            command_buffer[
                strlen(command_buffer)
            ] = '\0';

            HandleCommand(command_buffer);

            memset(
                command_buffer,
                0,
                sizeof(command_buffer)
            );

            continue;
        }

        {
            size_t len = strlen(command_buffer);

            if (len < RX_BUFFER_SIZE - 1)
            {
                command_buffer[len] = (char)ch;
                command_buffer[len + 1] = '\0';
            }
            else
            {
                memset(
                    command_buffer,
                    0,
                    sizeof(command_buffer)
                );

                UART1_SendStr("ERR:CMD_LONG\r\n");
            }
        }
    }
}

/* =========================================================
   15. 舵机平滑运动
   ========================================================= */

static void ArmMotionUpdate(void)
{
    base_now = MoveToward(
        base_now,
        base_target,
        BASE_STEP
    );

    arm_now = MoveToward(
        arm_now,
        arm_target,
        ARM_STEP
    );

    forearm_now = MoveToward(
        forearm_now,
        forearm_target,
        FOREARM_STEP
    );

    claw_now = MoveToward(
        claw_now,
        claw_target,
        CLAW_STEP
    );

    Servo_SetChannelAngle(
        BASE_CH,
        base_now
    );

    Servo_SetChannelAngle(
        ARM_CH,
        arm_now
    );

    Servo_SetChannelAngle(
        FOREARM_CH,
        forearm_now
    );

    Servo_SetChannelAngle(
        CLAW_CH,
        claw_now
    );
}

/* =========================================================
   16. 自动抓取状态机
   ========================================================= */

static void GrabCycleUpdate(void)
{
    if (!cycle_busy)
        return;

    switch (cycle_state)
    {
        /* 移动到目标 */

        case CYCLE_MOVE_TARGET:

            if (PositionReached())
            {
                claw_target = CLAW_CLOSE_ANGLE;

                wait_counter = 0;

                cycle_state = CYCLE_CLOSE;

                UART1_SendStr("GRABBING\r\n");
            }

            break;

        /* 夹爪闭合 */

        case CYCLE_CLOSE:

            if (
                fabsf(claw_now - claw_target) < 0.5f
            )
            {
                wait_counter++;

                if (wait_counter >= GRAB_WAIT_TICKS)
                {
                    SetArmTarget(
                        PLACE_BASE_ANGLE,
                        PLACE_ARM_ANGLE,
                        PLACE_FOREARM_ANGLE
                    );

                    cycle_state = CYCLE_MOVE_PLACE;

                    UART1_SendStr(
                        "MOVING_TO_PLACE\r\n"
                    );
                }
            }

            break;

        /* 移动到放置位置 */

        case CYCLE_MOVE_PLACE:

            if (PositionReached())
            {
                claw_target = CLAW_OPEN_ANGLE;

                wait_counter = 0;

                cycle_state = CYCLE_RELEASE;

                UART1_SendStr("RELEASING\r\n");
            }

            break;

        /* 释放物体 */

        case CYCLE_RELEASE:

            if (
                fabsf(claw_now - claw_target) < 0.5f
            )
            {
                wait_counter++;

                if (wait_counter >= RELEASE_WAIT_TICKS)
                {
                    SetArmTarget(
                        BASE_HOME_ANGLE,
                        ARM_HOME_ANGLE,
                        FOREARM_HOME_ANGLE
                    );

                    cycle_state = CYCLE_RETURN_HOME;

                    UART1_SendStr("RETURNING\r\n");
                }
            }

            break;

        /* 返回HOME */

        case CYCLE_RETURN_HOME:

            if (PositionReached())
            {
                cycle_state = CYCLE_FINISH;
            }

            break;

        /* 完成 */

        case CYCLE_FINISH:

            cycle_busy = 0;

            cycle_state = CYCLE_IDLE;

            UART1_SendStr("DONE:CYCLE\r\n");

            break;

        default:

            cycle_busy = 0;

            cycle_state = CYCLE_IDLE;

            break;
    }
}

/* =========================================================
   17. 主函数
   ========================================================= */

int main(void)
{
    SystemCoreClockUpdate();

    Delay_Init();

    SoftI2C_Init();

    PCA9685_Init();

    UART1_Init();

    Delay_Ms(100);

    /* 初始化四个舵机到预设角度 */

    Servo_SetChannelAngle(
        BASE_CH,
        BASE_HOME_ANGLE
    );

    Servo_SetChannelAngle(
        ARM_CH,
        ARM_HOME_ANGLE
    );

    Servo_SetChannelAngle(
        FOREARM_CH,
        FOREARM_HOME_ANGLE
    );

    Servo_SetChannelAngle(
        CLAW_CH,
        CLAW_OPEN_ANGLE
    );

    UART1_SendStr("SYSTEM_READY\r\n");

    while (1)
    {
        UART1_Process();

        ArmMotionUpdate();

        GrabCycleUpdate();

        Delay_Ms(UPDATE_PERIOD_MS);
    }
}

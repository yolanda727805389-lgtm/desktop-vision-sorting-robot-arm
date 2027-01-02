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

#define I2C_SCL_PORT       GPIOB
#define I2C_SCL_PIN        GPIO_Pin_6

#define I2C_SDA_PORT       GPIOB
#define I2C_SDA_PIN        GPIO_Pin_7

#define ARM_CH             0
#define BASE_CH            1
#define FOREARM_CH         2
#define CLAW_CH            3

/* =========================================================
   2. 舵机角度范围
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

/*
 * 原代码中：
 * CLAW_MIN/MAX = 115/135
 * CLAW_OPEN/CLOSE = 75/65
 *
 * 两组数值互相矛盾。
 *
 * 这里暂时按照原来的 OPEN=75、CLOSE=65
 * 将夹爪控制范围限制为 65~75 度。
 *
 * 这只是保守的软件限制，不代表已经完成机械校准。
 */
#define CLAW_MIN_ANGLE       65.0f
#define CLAW_MAX_ANGLE       75.0f

#define CLAW_OPEN_ANGLE      75.0f
#define CLAW_CLOSE_ANGLE     65.0f

/* =========================================================
   3. 放置位置
   ========================================================= */

#define PLACE_BASE_ANGLE      150.0f
#define PLACE_ARM_ANGLE       130.0f
#define PLACE_FOREARM_ANGLE   100.0f

/* =========================================================
   4. 运动参数
   ========================================================= */

#define BASE_STEP          0.8f
#define ARM_STEP           0.5f
#define FOREARM_STEP       0.5f
#define CLAW_STEP          1.0f

#define UPDATE_PERIOD_MS   20

#define GRAB_WAIT_TICKS    25
#define RELEASE_WAIT_TICKS 25

/* =========================================================
   5. 摇杆配置
   ========================================================= */

/*
 * 左摇杆：
 * VRx -> PA0 -> ADC1_IN0 -> BASE
 * VRy -> PA1 -> ADC1_IN1 -> ARM
 *
 * 右摇杆：
 * VRx -> PA2 -> ADC1_IN2 -> FOREARM
 * VRy -> PA3 -> ADC1_IN3 -> CLAW
 *
 * 按键：
 * 左 SW -> PB12 -> AUTO/MANUAL
 * 右 SW -> PB13 -> 夹爪开合
 */

#define JOY_LEFT_X_CHANNEL     ADC_Channel_0
#define JOY_LEFT_Y_CHANNEL     ADC_Channel_1
#define JOY_RIGHT_X_CHANNEL    ADC_Channel_2
#define JOY_RIGHT_Y_CHANNEL    ADC_Channel_3

#define JOY_LEFT_BUTTON_PORT   GPIOB
#define JOY_LEFT_BUTTON_PIN    GPIO_Pin_12

#define JOY_RIGHT_BUTTON_PORT  GPIOB
#define JOY_RIGHT_BUTTON_PIN   GPIO_Pin_13

/* ADC中心死区 */
#define JOY_DEADZONE           250

/* 摇杆最大控制速度：度/秒 */
#define JOY_BASE_SPEED         60.0f
#define JOY_ARM_SPEED          35.0f
#define JOY_FOREARM_SPEED      45.0f
#define JOY_CLAW_SPEED         20.0f

/* 按键消抖 */
#define BUTTON_DEBOUNCE_TICKS  3

/* 中心校准采样次数 */
#define JOY_CALIBRATION_COUNT  32

/* =========================================================
   6. 全局变量
   ========================================================= */

static float ClampAngle(
    float value,
    float min_value,
    float max_value
);

/* =========================================================
   7. 控制模式
   ========================================================= */

typedef enum
{
    CONTROL_AUTO = 0,
    CONTROL_MANUAL
} ControlMode;

static ControlMode control_mode = CONTROL_AUTO;

/* AUTO模式下允许Python控制 */
static uint8_t auto_mode = 1;

/* =========================================================
   8. 自动抓取状态机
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

static uint8_t cycle_busy = 0;

static uint16_t wait_counter = 0;

/* =========================================================
   9. 当前角度和目标角度
   ========================================================= */

static float base_now = BASE_HOME_ANGLE;
static float arm_now = ARM_HOME_ANGLE;
static float forearm_now = FOREARM_HOME_ANGLE;
static float claw_now = CLAW_OPEN_ANGLE;

static float base_target = BASE_HOME_ANGLE;
static float arm_target = ARM_HOME_ANGLE;
static float forearm_target = FOREARM_HOME_ANGLE;
static float claw_target = CLAW_OPEN_ANGLE;

/* =========================================================
   10. 摇杆变量
   ========================================================= */

static uint16_t joy_left_x_center = 2048;
static uint16_t joy_left_y_center = 2048;
static uint16_t joy_right_x_center = 2048;
static uint16_t joy_right_y_center = 2048;

static uint16_t joy_left_x = 2048;
static uint16_t joy_left_y = 2048;
static uint16_t joy_right_x = 2048;
static uint16_t joy_right_y = 2048;

static uint8_t claw_button_state = 0;

/* =========================================================
   11. 软件I2C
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
    uint16_t timeout = 0;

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
   12. PCA9685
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
        (uint8_t)(
            25000000.0f /
            (4096.0f * PCA9685_FREQ) - 1.0f
        );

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
   13. 角度辅助函数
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

/* =========================================================
   14. 舵机控制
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
     * 500us ~ 2500us
     * 对应 0 ~ 180度
     *
     * 需要根据实际舵机校准。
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
   15. USART1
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
   16. ADC摇杆初始化
   ========================================================= */

static void Joystick_ADC_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};

    ADC_InitTypeDef ADC_InitStructure = {0};

    RCC_APB2PeriphClockCmd(
        RCC_APB2Periph_GPIOA |
        RCC_APB2Periph_ADC1,
        ENABLE
    );

    RCC_ADCCLKConfig(RCC_PCLK2_Div6);

    /* PA0 PA1 PA2 PA3 设置为模拟输入 */

    GPIO_InitStructure.GPIO_Pin =
        GPIO_Pin_0 |
        GPIO_Pin_1 |
        GPIO_Pin_2 |
        GPIO_Pin_3;

    GPIO_InitStructure.GPIO_Mode =
        GPIO_Mode_AIN;

    GPIO_Init(GPIOA, &GPIO_InitStructure);

    ADC_InitStructure.ADC_Mode =
        ADC_Mode_Independent;

    ADC_InitStructure.ADC_ScanConvMode =
        DISABLE;

    ADC_InitStructure.ADC_ContinuousConvMode =
        DISABLE;

    ADC_InitStructure.ADC_ExternalTrigConv =
        ADC_ExternalTrigConv_None;

    ADC_InitStructure.ADC_DataAlign =
        ADC_DataAlign_Right;

    ADC_InitStructure.ADC_NbrOfChannel = 1;

    ADC_Init(ADC1, &ADC_InitStructure);

    ADC_Cmd(ADC1, ENABLE);

    ADC_ResetCalibration(ADC1);

    while (ADC_GetResetCalibrationStatus(ADC1));

    ADC_StartCalibration(ADC1);

    while (ADC_GetCalibrationStatus(ADC1));
}

/* =========================================================
   17. ADC读取
   ========================================================= */

static uint16_t ADC_ReadChannel(uint8_t channel)
{
    uint16_t value;

    ADC_RegularChannelConfig(
        ADC1,
        channel,
        1,
        ADC_SampleTime_239Cycles5
    );

    ADC_SoftwareStartConvCmd(
        ADC1,
        ENABLE
    );

    while (
        ADC_GetFlagStatus(
            ADC1,
            ADC_FLAG_EOC
        ) == RESET
    );

    value = ADC_GetConversionValue(ADC1);

    ADC_ClearFlag(ADC1, ADC_FLAG_EOC);

    return value;
}

/* =========================================================
   18. 摇杆中心校准
   ========================================================= */

static void Joystick_Calibrate(void)
{
    uint32_t sum_lx = 0;
    uint32_t sum_ly = 0;
    uint32_t sum_rx = 0;
    uint32_t sum_ry = 0;

    uint8_t i;

    UART1_SendStr("JOY:CALIBRATING\r\n");

    for (i = 0; i < JOY_CALIBRATION_COUNT; i++)
    {
        sum_lx += ADC_ReadChannel(JOY_LEFT_X_CHANNEL);
        sum_ly += ADC_ReadChannel(JOY_LEFT_Y_CHANNEL);

        sum_rx += ADC_ReadChannel(JOY_RIGHT_X_CHANNEL);
        sum_ry += ADC_ReadChannel(JOY_RIGHT_Y_CHANNEL);

        Delay_Ms(5);
    }

    joy_left_x_center =
        (uint16_t)(sum_lx / JOY_CALIBRATION_COUNT);

    joy_left_y_center =
        (uint16_t)(sum_ly / JOY_CALIBRATION_COUNT);

    joy_right_x_center =
        (uint16_t)(sum_rx / JOY_CALIBRATION_COUNT);

    joy_right_y_center =
        (uint16_t)(sum_ry / JOY_CALIBRATION_COUNT);

    UART1_SendStr("JOY:CALIBRATION_DONE\r\n");
}

/* =========================================================
   19. 摇杆按键初始化
   ========================================================= */

static void Joystick_Button_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};

    RCC_APB2PeriphClockCmd(
        RCC_APB2Periph_GPIOB,
        ENABLE
    );

    GPIO_InitStructure.GPIO_Pin =
        JOY_LEFT_BUTTON_PIN |
        JOY_RIGHT_BUTTON_PIN;

    GPIO_InitStructure.GPIO_Mode =
        GPIO_Mode_IPU;

    GPIO_InitStructure.GPIO_Speed =
        GPIO_Speed_50MHz;

    GPIO_Init(GPIOB, &GPIO_InitStructure);
}

/* =========================================================
   20. 读取四个摇杆轴
   ========================================================= */

static void Joystick_ReadAll(void)
{
    joy_left_x =
        ADC_ReadChannel(JOY_LEFT_X_CHANNEL);

    joy_left_y =
        ADC_ReadChannel(JOY_LEFT_Y_CHANNEL);

    joy_right_x =
        ADC_ReadChannel(JOY_RIGHT_X_CHANNEL);

    joy_right_y =
        ADC_ReadChannel(JOY_RIGHT_Y_CHANNEL);
}

/* =========================================================
   21. 摇杆输入映射
   ========================================================= */

/*
 * 输入范围：
 * 0 ~ 4095
 *
 * 中心：
 * 启动时自动校准
 *
 * 超过死区才控制舵机。
 */

static float Joystick_GetDirection(
    uint16_t value,
    uint16_t center
)
{
    int32_t difference;

    difference = (int32_t)value - (int32_t)center;

    if (difference > JOY_DEADZONE)
        return (float)(difference - JOY_DEADZONE) /
               (4095.0f - center - JOY_DEADZONE);

    if (difference < -JOY_DEADZONE)
        return (float)(difference + JOY_DEADZONE) /
               (center - JOY_DEADZONE);

    return 0.0f;
}

/* =========================================================
   22. 摇杆控制舵机
   ========================================================= */

static void Joystick_ControlUpdate(void)
{
    float lx;
    float ly;
    float rx;
    float ry;

    float dt;

    if (control_mode != CONTROL_MANUAL)
        return;

    if (cycle_busy)
        return;

    Joystick_ReadAll();

    lx = Joystick_GetDirection(
        joy_left_x,
        joy_left_x_center
    );

    ly = Joystick_GetDirection(
        joy_left_y,
        joy_left_y_center
    );

    rx = Joystick_GetDirection(
        joy_right_x,
        joy_right_x_center
    );

    ry = Joystick_GetDirection(
        joy_right_y,
        joy_right_y_center
    );

    dt = UPDATE_PERIOD_MS / 1000.0f;

    /*
     * 左摇杆 X：BASE
     */

    base_target +=
        lx * JOY_BASE_SPEED * dt;

    /*
     * 左摇杆 Y：ARM
     *
     * 这里采用负方向。
     * 如果实际上下方向相反，
     * 将负号改成正号即可。
     */

    arm_target -=
        ly * JOY_ARM_SPEED * dt;

    /*
     * 右摇杆 X：FOREARM
     */

    forearm_target +=
        rx * JOY_FOREARM_SPEED * dt;

    /*
     * 右摇杆 Y：CLAW
     */

    claw_target -=
        ry * JOY_CLAW_SPEED * dt;

    /* 限制角度范围 */

    base_target = ClampAngle(
        base_target,
        BASE_MIN_ANGLE,
        BASE_MAX_ANGLE
    );

    arm_target = ClampAngle(
        arm_target,
        ARM_MIN_ANGLE,
        ARM_MAX_ANGLE
    );

    forearm_target = ClampAngle(
        forearm_target,
        FOREARM_MIN_ANGLE,
        FOREARM_MAX_ANGLE
    );

    claw_target = ClampAngle(
        claw_target,
        CLAW_MIN_ANGLE,
        CLAW_MAX_ANGLE
    );
}

/* =========================================================
   23. 按键消抖和模式切换
   ========================================================= */

static uint8_t left_button_last = 1;
static uint8_t left_button_stable = 1;
static uint8_t left_button_count = 0;

static uint8_t right_button_last = 1;
static uint8_t right_button_stable = 1;
static uint8_t right_button_count = 0;

/*
 * 返回1表示检测到一次有效按下事件。
 */

static uint8_t Button_Update(
    uint8_t pin_state,
    uint8_t *last_state,
    uint8_t *stable_state,
    uint8_t *counter
)
{
    if (pin_state != *last_state)
    {
        *last_state = pin_state;
        *counter = 0;
    }
    else
    {
        if (*counter < BUTTON_DEBOUNCE_TICKS)
            (*counter)++;
    }

    if (*counter >= BUTTON_DEBOUNCE_TICKS)
    {
        if (pin_state != *stable_state)
        {
            *stable_state = pin_state;

            /* 低电平表示按下 */

            if (*stable_state == 0)
                return 1;
        }
    }

    return 0;
}

/* =========================================================
   24. 模式切换
   ========================================================= */

static void ControlMode_Toggle(void)
{
    /*
     * 自动抓取过程中不允许切换。
     */

    if (cycle_busy)
    {
        UART1_SendStr("ERR:BUSY_MODE\r\n");
        return;
    }

    if (control_mode == CONTROL_AUTO)
    {
        control_mode = CONTROL_MANUAL;

        auto_mode = 0;

        /*
         * 保持当前角度，不突然移动。
         */

        base_target = base_now;
        arm_target = arm_now;
        forearm_target = forearm_now;
        claw_target = claw_now;

        UART1_SendStr("MODE:MANUAL\r\n");
    }
    else
    {
        control_mode = CONTROL_AUTO;

        auto_mode = 1;

        /*
         * 切回AUTO时仍保持当前位置。
         * 等待Python下一条POS命令。
         */

        base_target = base_now;
        arm_target = arm_now;
        forearm_target = forearm_now;
        claw_target = claw_now;

        UART1_SendStr("MODE:AUTO\r\n");
    }
}

/* =========================================================
   25. 手动夹爪按键
   ========================================================= */

static void Claw_Toggle(void)
{
    if (control_mode != CONTROL_MANUAL)
        return;

    if (cycle_busy)
        return;

    if (claw_button_state == 0)
    {
        claw_target = CLAW_CLOSE_ANGLE;
        claw_button_state = 1;

        UART1_SendStr("CLAW:CLOSE\r\n");
    }
    else
    {
        claw_target = CLAW_OPEN_ANGLE;
        claw_button_state = 0;

        UART1_SendStr("CLAW:OPEN\r\n");
    }
}

/* =========================================================
   26. 摇杆按键扫描
   ========================================================= */

static void Joystick_Button_Update(void)
{
    uint8_t left_state;
    uint8_t right_state;

    left_state = GPIO_ReadInputDataBit(
        JOY_LEFT_BUTTON_PORT,
        JOY_LEFT_BUTTON_PIN
    );

    right_state = GPIO_ReadInputDataBit(
        JOY_RIGHT_BUTTON_PORT,
        JOY_RIGHT_BUTTON_PIN
    );

    if (
        Button_Update(
            left_state,
            &left_button_last,
            &left_button_stable,
            &left_button_count
        )
    )
    {
        ControlMode_Toggle();
    }

    if (
        Button_Update(
            right_state,
            &right_button_last,
            &right_button_stable,
            &right_button_count
        )
    )
    {
        Claw_Toggle();
    }
}

/* =========================================================
   27. 设置机械臂目标
   ========================================================= */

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
   28. 开始抓取流程
   ========================================================= */

static void StartGrabCycle(void)
{
    if (cycle_busy)
        return;

    if (control_mode != CONTROL_AUTO)
        return;

    cycle_busy = 1;

    cycle_state = CYCLE_MOVE_TARGET;

    wait_counter = 0;

    UART1_SendStr("MOVING_TO_TARGET\r\n");
}

/* =========================================================
   29. 浮点数解析
   ========================================================= */

static uint8_t ParseFloat(
    char *str,
    float *value
)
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
        integer_part =
            integer_part * 10 + (*str - '0');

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
                decimal_part =
                    decimal_part * 10 + (*str - '0');

                decimal_divisor *= 10;
            }

            str++;

            has_digit = 1;
        }
    }

    if (!has_digit)
        return 0;

    /* 不允许数字后面出现其他字符 */

    if (*str != '\0')
        return 0;

    *value = sign * (
        (float)integer_part +
        (float)decimal_part / (float)decimal_divisor
    );

    return 1;
}

/* =========================================================
   30. POS绝对角度解析
   ========================================================= */

static void HandlePOS(char *command)
{
    float base = 0.0f;
    float arm = 0.0f;
    float forearm = 0.0f;

    char *p;
    char *comma1;
    char *comma2;

    if (control_mode != CONTROL_AUTO)
    {
        UART1_SendStr("ERR:MANUAL\r\n");
        return;
    }

    if (strncmp(command, "POS:", 4) != 0)
    {
        UART1_SendStr("ERR:POS_PREFIX\r\n");
        return;
    }

    p = command + 4;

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

    *comma1 = '\0';
    *comma2 = '\0';

    if (
        !ParseFloat(p, &base) ||
        !ParseFloat(comma1 + 1, &arm) ||
        !ParseFloat(comma2 + 1, &forearm)
    )
    {
        UART1_SendStr("ERR:POS_PARSE3\r\n");
        return;
    }

    if (
        base < BASE_MIN_ANGLE ||
        base > BASE_MAX_ANGLE ||

        arm < ARM_MIN_ANGLE ||
        arm > ARM_MAX_ANGLE ||

        forearm < FOREARM_MIN_ANGLE ||
        forearm > FOREARM_MAX_ANGLE
    )
    {
        UART1_SendStr("ERR:POS_RANGE\r\n");
        return;
    }

    if (cycle_busy)
    {
        UART1_SendStr("ERR:BUSY\r\n");
        return;
    }

    base_target = base;
    arm_target = arm;
    forearm_target = forearm;

    UART1_SendStr("OK:POS\r\n");

    if (auto_mode == 1)
    {
        StartGrabCycle();
    }
}

/* =========================================================
   31. 串口命令处理
   ========================================================= */

static void HandleCommand(char *line)
{
    if (strcmp(line, "PING") == 0)
    {
        UART1_SendStr("PONG\r\n");
    }

    else if (strcmp(line, "AUTO:1") == 0)
    {
        if (control_mode != CONTROL_AUTO)
        {
            UART1_SendStr("ERR:MANUAL\r\n");
            return;
        }

        auto_mode = 1;

        UART1_SendStr("OK:AUTO1\r\n");
    }

    else if (strcmp(line, "AUTO:0") == 0)
    {
        auto_mode = 0;

        /*
         * 取消自动抓取流程并保持当前角度。
         *
         * 这不是硬件急停。
         */

        if (cycle_busy)
        {
            UART1_SendStr("ERR:BUSY\r\n");
            return;
        }

        UART1_SendStr("OK:AUTO0\r\n");
    }

    else if (strcmp(line, "HOME") == 0)
    {
        if (!cycle_busy)
        {
            if (control_mode != CONTROL_AUTO)
            {
                UART1_SendStr("ERR:MANUAL\r\n");
                return;
            }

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
   32. 串口接收处理
   ========================================================= */

static void UART1_Process(void)
{
    static uint8_t command_length = 0;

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
            command_buffer[command_length] = '\0';

            if (command_length > 0)
            {
                HandleCommand(command_buffer);
            }

            command_length = 0;

            continue;
        }

        if (command_length < RX_BUFFER_SIZE - 1)
        {
            command_buffer[command_length++] = (char)ch;
        }
        else
        {
            command_length = 0;

            UART1_SendStr("ERR:CMD_LONG\r\n");
        }
    }
}

/* =========================================================
   33. 舵机平滑运动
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
   34. 自动抓取状态机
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
   35. 主函数
   ========================================================= */

int main(void)
{
    SystemCoreClockUpdate();

    Delay_Init();

    /* 初始化软件I2C */

    SoftI2C_Init();

    /* 初始化PCA9685 */

    PCA9685_Init();

    /* 初始化串口 */

    UART1_Init();

    /* 初始化ADC */

    Joystick_ADC_Init();

    /* 初始化摇杆按键 */

    Joystick_Button_Init();

    Delay_Ms(100);

    /*
     * 上电默认AUTO模式。
     */

    control_mode = CONTROL_AUTO;

    auto_mode = 1;

    /*
     * 上电后摇杆必须保持在中心位置，
     * MCU会自动校准四个轴的中心值。
     */

    Joystick_Calibrate();

    /* 初始化四个舵机 */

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

    Delay_Ms(100);

    UART1_SendStr("SYSTEM_READY\r\n");

    UART1_SendStr("MODE:AUTO\r\n");

    while (1)
    {
        /* 1. 处理Python串口命令 */
        UART1_Process();

        /* 2. 扫描两个摇杆按键 */
        Joystick_Button_Update();

        /* 3. MANUAL模式下读取摇杆 */
        if (control_mode == CONTROL_MANUAL)
        {
            Joystick_ControlUpdate();
        }

        /* 4. 更新四个舵机 */
        ArmMotionUpdate();

        /* 5. 更新自动抓取状态机 */
        GrabCycleUpdate();

        Delay_Ms(UPDATE_PERIOD_MS);
    }
}
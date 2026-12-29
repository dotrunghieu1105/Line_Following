
#include "stm32f4xx.h"
#include <stdint.h>

/*================================================
  1. CAU HINH HE THONG
================================================*/

#define NUM_SENSORS       5

#define PWM_MAX           999
#define BASE_SPEED        600

#define KP                220.0f
#define KI                0.0f
#define KD                90.0f

#define LINE_THRESHOLD    1000

volatile uint16_t sensor_raw[NUM_SENSORS] = {0};

volatile uint8_t car_running = 1;

float error = 0.0f;
float previous_error = 0.0f;
float integral = 0.0f;

float last_error = 0.0f;


/*================================================
  2. CLOCK + SYSTICK
  Firmware uses HSI = 16 MHz, AHB/APB prescalers = 1.
================================================*/

void Clock_Init_HSI16(void)
{
    /* Ensure the internal 16 MHz HSI clock is running. */
    RCC->CR |= (1U << 0);
    while((RCC->CR & (1U << 1)) == 0U);

    /* Select HSI as SYSCLK and set AHB, APB1 and APB2 to /1. */
    RCC->CFGR &= ~(
          (3U << 0)   /* SW: HSI */
        | (15U << 4)  /* HPRE: AHB /1 */
        | (7U << 10)  /* PPRE1: APB1 /1 */
        | (7U << 13)  /* PPRE2: APB2 /1 */
    );

    while((RCC->CFGR & (3U << 2)) != 0U);
}

void SysTick_Init(void)
{
    SysTick->LOAD = 15999;
    SysTick->VAL = 0;
    SysTick->CTRL = 5;
}

void Delay_ms(uint32_t ms)
{
    while(ms--)
    {
        while(!(SysTick->CTRL & (1U << 16)));
    }
}


/*================================================
  3. KHOI TAO GPIO
================================================*/

void GPIO_Init(void)
{
    /* Enable GPIOA, GPIOB, GPIOC clocks */

    RCC->AHB1ENR |= (1U << 0)
                  | (1U << 1)
                  | (1U << 2);

    /*----------------------------------------
      ADC pins: PA0, PA1, PA4, PC0, PC1
      Analog mode = 11
    ----------------------------------------*/

    GPIOA->MODER &= ~((3U << 0) | (3U << 2) | (3U << 8));
    GPIOA->MODER |=  (3U << 0) | (3U << 2) | (3U << 8);

    GPIOC->MODER &= ~((3U << 0) | (3U << 2));
    GPIOC->MODER |=  (3U << 0) | (3U << 2);

    /* No pull-up/pull-down on analog inputs. */
    GPIOA->PUPDR &= ~((3U << 0) | (3U << 2) | (3U << 8));
    GPIOC->PUPDR &= ~((3U << 0) | (3U << 2));

    /*----------------------------------------
      L298N direction pins:
      PB8, PB9, PB10, PB11
    ----------------------------------------*/

    GPIOB->MODER &= ~(
          (3U << 16)
        | (3U << 18)
        | (3U << 20)
        | (3U << 22)
    );

    GPIOB->MODER |= (
          (1U << 16)
        | (1U << 18)
        | (1U << 20)
        | (1U << 22)
    );

    GPIOB->OTYPER &= ~(
          (1U << 8)
        | (1U << 9)
        | (1U << 10)
        | (1U << 11)
    );

    GPIOB->ODR &= ~(
          (1U << 8)
        | (1U << 9)
        | (1U << 10)
        | (1U << 11)
    );

    /*----------------------------------------
      PA6, PA7: TIM3 Alternate Function AF2
    ----------------------------------------*/

    GPIOA->MODER &= ~(
          (3U << 12)
        | (3U << 14)
    );

    GPIOA->MODER |= (
          (2U << 12)
        | (2U << 14)
    );

    GPIOA->AFR[0] &= ~(
          (15U << 24)
        | (15U << 28)
    );

    GPIOA->AFR[0] |= (
          (2U << 24)
        | (2U << 28)
    );

    /*----------------------------------------
      PA2, PA3: USART2 AF7
    ----------------------------------------*/

    GPIOA->MODER &= ~(
          (3U << 4)
        | (3U << 6)
    );

    GPIOA->MODER |= (
          (2U << 4)
        | (2U << 6)
    );

    GPIOA->AFR[0] &= ~(
          (15U << 8)
        | (15U << 12)
    );

    GPIOA->AFR[0] |= (
          (7U << 8)
        | (7U << 12)
    );
}


/*================================================
  4. ADC1 + DMA2 STREAM0
================================================*/

void ADC_DMA_Init(void)
{
    /* Enable ADC1 clock */

    RCC->APB2ENR |= (1U << 8);

    /* Enable DMA2 clock */

    RCC->AHB1ENR |= (1U << 22);

    /* ADC clock = PCLK2 / 4 */

    ADC->CCR &= ~(3U << 16);
    ADC->CCR |=  (1U << 16);

    /* Disable ADC before configuration */

    ADC1->CR2 = 0;
    ADC1->CR1 = 0;

    /* Scan mode */

    ADC1->CR1 |= (1U << 8);

    /* Sampling time: 84 cycles */

    ADC1->SMPR2 |= (4U << 0)
                 | (4U << 3)
                 | (4U << 12);

    ADC1->SMPR1 |= (4U << 0)
                 | (4U << 3);

    /* Five conversions */

    ADC1->SQR1 &= ~(15U << 20);
    ADC1->SQR1 |=  (4U << 20);

    /* Sequence:
       1: Channel 0
       2: Channel 1
       3: Channel 4
       4: Channel 10
       5: Channel 11
    */

    ADC1->SQR3 =
          (0U  << 0)
        | (1U  << 5)
        | (4U  << 10)
        | (10U << 15)
        | (11U << 20);

    /*----------------------------------------
      DMA2 Stream0 Channel0
    ----------------------------------------*/

    DMA2_Stream0->CR &= ~(1U << 0);

    while(DMA2_Stream0->CR & (1U << 0));

    DMA2_Stream0->CR = 0;

    /* Clear all pending Stream0 status flags before enabling DMA. */
    DMA2->LIFCR = 0x3DU;

    DMA2_Stream0->PAR =
        (uint32_t)&ADC1->DR;

    DMA2_Stream0->M0AR =
        (uint32_t)sensor_raw;

    DMA2_Stream0->NDTR = NUM_SENSORS;

    DMA2_Stream0->CR =
          (1U << 10)       /* Memory increment */
        | (1U << 8)        /* Circular mode */
        | (1U << 11)       /* Peripheral 16-bit */
        | (1U << 13)       /* Memory 16-bit */
        | (2U << 16);      /* High priority */

    /* Enable DMA */

    DMA2_Stream0->CR |= (1U << 0);

    /* ADC continuous conversion */

    ADC1->CR2 |= (1U << 1);

    /*
       DMA = 1: enable DMA requests.
       DDS = 1: continue DMA requests after each conversion sequence.
       Do not set bit 14 here: on STM32F4 it is EOCS, not a DMA enable bit.
    */
    ADC1->CR2 |= (1U << 8) | (1U << 9);

    /* Enable ADC */

    ADC1->CR2 |= (1U << 0);

    Delay_ms(2);

    /* Start conversion */

    ADC1->CR2 |= (1U << 30);
}


/*================================================
  5. TIM3 PWM
================================================*/

void TIM3_PWM_Init(void)
{
    /* Enable TIM3 clock */

    RCC->APB1ENR |= (1U << 1);

    /* Timer clock = 16MHz */

    TIM3->PSC = 15;

    /* PWM frequency = 1kHz */

    TIM3->ARR = PWM_MAX;

    /* Channel 1: PWM mode 1 */

    TIM3->CCMR1 &= ~(7U << 4);
    TIM3->CCMR1 |=  (6U << 4);
    TIM3->CCMR1 |=  (1U << 3);

    /* Channel 2: PWM mode 1 */

    TIM3->CCMR1 &= ~(7U << 12);
    TIM3->CCMR1 |=  (6U << 12);
    TIM3->CCMR1 |=  (1U << 11);

    /* Enable output CH1 and CH2 */

    TIM3->CCER |= (1U << 0)
                | (1U << 4);

    /* Initial duty cycle */

    TIM3->CCR1 = 0;
    TIM3->CCR2 = 0;

    /* Auto-reload preload and load PSC/ARR immediately. */

    TIM3->CR1 |= (1U << 7);
    TIM3->CNT = 0;
    TIM3->EGR = (1U << 0); /* UG: update event loads prescaler. */

    /* Enable timer */

    TIM3->CR1 |= (1U << 0);
}


/*================================================
  6. USART2 - JDY31
================================================*/

void USART2_Init(void)
{
    RCC->APB1ENR |= (1U << 17);

    /* Baudrate 9600 at 16MHz */

    USART2->BRR = 1667;

    /* Enable transmitter, receiver and USART */

    USART2->CR1 =
          (1U << 3)
        | (1U << 2)
        | (1U << 13);
}


uint8_t Bluetooth_Read(void)
{
    if(USART2->SR & (1U << 5))
    {
        return (uint8_t)USART2->DR;
    }

    return 0;
}


void Bluetooth_Control(void)
{
    uint8_t cmd = Bluetooth_Read();

    if(cmd == 'S' || cmd == 's' || cmd == '0')
    {
        car_running = 0;
    }

    if(cmd == 'G' || cmd == 'g' || cmd == '1')
    {
        car_running = 1;
    }
}


/*================================================
  7. DIEU KHIEN DONG CO L298N
================================================*/

/*
   Motor Left:
   IN1 = PB8
   IN2 = PB9

   Motor Right:
   IN3 = PB10
   IN4 = PB11

   ENA = PA6 / TIM3_CH1
   ENB = PA7 / TIM3_CH2
*/

void Motor_Stop(void)
{
    TIM3->CCR1 = 0;
    TIM3->CCR2 = 0;

    GPIOB->ODR &= ~(
          (1U << 8)
        | (1U << 9)
        | (1U << 10)
        | (1U << 11)
    );
}


void Motor_Set(int left, int right)
{
    /* Limit motor speed */

    if(left > PWM_MAX) left = PWM_MAX;
    if(left < -PWM_MAX) left = -PWM_MAX;

    if(right > PWM_MAX) right = PWM_MAX;
    if(right < -PWM_MAX) right = -PWM_MAX;

    /* Left motor direction */

    if(left >= 0)
    {
        GPIOB->BSRR = (1U << 8);
        GPIOB->BSRR = (1U << (9 + 16));
    }
    else
    {
        GPIOB->BSRR = (1U << 9);
        GPIOB->BSRR = (1U << (8 + 16));
        left = -left;
    }

    /* Right motor direction */

    if(right >= 0)
    {
        GPIOB->BSRR = (1U << 10);
        GPIOB->BSRR = (1U << (11 + 16));
    }
    else
    {
        GPIOB->BSRR = (1U << 11);
        GPIOB->BSRR = (1U << (10 + 16));
        right = -right;
    }

    /* PWM duty cycle */

    TIM3->CCR1 = left;
    TIM3->CCR2 = right;
}


/*================================================
  8. DOC VI TRI LINE
================================================*/

/*
   White: ADC approximately 4095
   Black: ADC approximately 0

   Sensor order:
   S1       S2       S3       S4       S5
   LEFT -------------------------- RIGHT
*/

float Read_Line_Position(void)
{
    int32_t weights[NUM_SENSORS] =
    {
        -2000,
        -1000,
        0,
        1000,
        2000
    };

    uint32_t total = 0;
    int32_t weighted_sum = 0;

    for(int i = 0; i < NUM_SENSORS; i++)
    {
        uint16_t value = sensor_raw[i];

        /* Convert ADC to black-line intensity */

        uint16_t black = 4095 - value;

        total += black;

        weighted_sum +=
            (int32_t)black * weights[i];
    }

    /* Lost line */

    if(total < LINE_THRESHOLD)
    {
        if(last_error >= 0)
            return 2.0f;

        else
            return -2.0f;
    }

    /* Calculate normalized position */

    float position =
        (float)weighted_sum / (float)total;

    last_error = position;

    return position / 1000.0f;
}


/*================================================
  9. PID CONTROL
================================================*/

void PID_Control(void)
{
    error = Read_Line_Position();

    integral += error;

    /* Prevent integral windup */

    if(integral > 100.0f)
        integral = 100.0f;

    if(integral < -100.0f)
        integral = -100.0f;

    float derivative =
        error - previous_error;

    float correction =
          KP * error
        + KI * integral
        + KD * derivative;

    int left_speed =
        (int)(BASE_SPEED + correction);

    int right_speed =
        (int)(BASE_SPEED - correction);

    /* Limit speed */

    if(left_speed > PWM_MAX)
        left_speed = PWM_MAX;

    if(left_speed < 0)
        left_speed = 0;

    if(right_speed > PWM_MAX)
        right_speed = PWM_MAX;

    if(right_speed < 0)
        right_speed = 0;

    Motor_Set(left_speed, right_speed);

    previous_error = error;
}


/*================================================
  10. MAIN
================================================*/

int main(void)
{
    /* Establish the clock assumptions before initializing peripherals. */

    Clock_Init_HSI16();
    SysTick_Init();

    GPIO_Init();

    ADC_DMA_Init();

    TIM3_PWM_Init();

    USART2_Init();

    Motor_Stop();

    Delay_ms(500);

    while(1)
    {
        /* Receive Bluetooth command */

        Bluetooth_Control();

        if(car_running)
        {
            PID_Control();
        }
        else
        {
            Motor_Stop();

            integral = 0;
            previous_error = 0;
        }

        /* PID sampling interval */

        Delay_ms(10);
    }
}

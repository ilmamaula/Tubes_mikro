/*
 * Simon Says - STM32F411CEU6
 *
 * OLED   : PB6 SCL, PB7 SDA (I2C1)
 * LED    : PA6, PA7, PB0, PB1 (TIM3 CH1-CH4)
 * Tombol : PA1 - PA4 (EXTI1 - EXTI4)
 * Buzzer : PA8 (TIM1 CH1)
 * Pot    : PA5 (ADC1 IN5)
 */
#include "stm32f4xx.h"

#define OLED_ADDR   0x3C
#define MAX_LEVEL   20
#define TIMEOUT_MS  5000
#define BTN_MASK    0x1EU

#define TEST_MODE   0

static const uint16_t TONE[4] = { 415, 310, 252, 209 };
static const uint8_t BTN_MAP[4] = { 0, 1, 2, 3 };

static volatile uint32_t tick_ms   = 0;
static volatile int8_t   btn       = -1;
static volatile uint8_t  accept    = 0;
static volatile uint8_t  timed_out = 0;

static uint8_t  seq[MAX_LEVEL];
static uint32_t seed = 12345;
static uint8_t  speed = 1;

static uint32_t millis(void) { return tick_ms; }

static void nvic_enable(IRQn_Type irq, uint8_t prio)
{
    uint32_t n = (uint32_t)irq;
    NVIC->IP[n] = (uint8_t)(prio << 4);
    NVIC->ISER[n >> 5] = 1U << (n & 0x1FU);
}

/* interrupt */

void TIM2_IRQHandler(void)
{
    if (TIM2->SR & TIM_SR_UIF) {
        TIM2->SR = ~TIM_SR_UIF;
        tick_ms++;
    }
}

void TIM4_IRQHandler(void)
{
    if (TIM4->SR & TIM_SR_UIF) {
        TIM4->SR = ~TIM_SR_UIF;
        timed_out = 1;
    }
}

static void button_isr(uint8_t n)
{
    static uint32_t last = 0;

    if (!accept || btn >= 0) return;
    if ((tick_ms - last) < 80) return;
    last = tick_ms;
    btn = (int8_t)BTN_MAP[n];
}

void EXTI1_IRQHandler(void) { EXTI->PR = EXTI_PR_PR1; button_isr(0); }
void EXTI2_IRQHandler(void) { EXTI->PR = EXTI_PR_PR2; button_isr(1); }
void EXTI3_IRQHandler(void) { EXTI->PR = EXTI_PR_PR3; button_isr(2); }
void EXTI4_IRQHandler(void) { EXTI->PR = EXTI_PR_PR4; button_isr(3); }

static void delay_ms(uint32_t ms)
{
    uint32_t t0 = tick_ms;
    while ((tick_ms - t0) < ms) __WFI();
}

static void timeout_start(void)
{
    TIM4->CR1 &= ~TIM_CR1_CEN;
    TIM4->CNT = 0;
    TIM4->SR  = 0;
    timed_out = 0;
    TIM4->CR1 |= TIM_CR1_CEN;
}

static void timeout_stop(void)
{
    TIM4->CR1 &= ~TIM_CR1_CEN;
}

static void led_set(uint8_t i, uint8_t v)
{
    (&TIM3->CCR1)[i] = ((uint32_t)v * v) / 255U;
}

static void led_all(uint8_t v)
{
    for (uint8_t i = 0; i < 4; i++) led_set(i, v);
}

static void buzzer(uint32_t hz)
{
    if (hz == 0) { TIM1->CCR1 = 0; return; }
    uint32_t arr = 1000000U / hz - 1U;
    TIM1->ARR  = arr;
    TIM1->CCR1 = arr / 2U;
}

static uint16_t adc_read(void)
{
    ADC1->CR2 |= ADC_CR2_SWSTART;
    while (!(ADC1->SR & ADC_SR_EOC)) { }
    return (uint16_t)ADC1->DR;
}

/* 1..9, rata-rata 8 sampel */
static uint8_t read_speed(void)
{
    uint32_t sum = 0;
    for (int i = 0; i < 8; i++) sum += adc_read();
    return (uint8_t)((sum / 8U) / 456U + 1U);
}

static uint32_t rnd(void)
{
    seed ^= seed << 13;
    seed ^= seed >> 17;
    seed ^= seed << 5;
    return seed;
}

static void wait_release(void)
{
    uint32_t t0 = millis();
    accept = 0;
    while (((GPIOA->IDR & BTN_MASK) != BTN_MASK) && (millis() - t0) < 2000U) { }
    delay_ms(60);
    btn = -1;
}

/* OLED */

static uint8_t oled_buf[1024];

static const uint8_t FONT[36][5] = {
    {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},{0x42,0x61,0x51,0x49,0x46},
    {0x21,0x41,0x45,0x4B,0x31},{0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},
    {0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},{0x36,0x49,0x49,0x49,0x36},
    {0x06,0x49,0x49,0x29,0x1E},
    {0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},
    {0x3E,0x41,0x49,0x49,0x7A},{0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},
    {0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},{0x7F,0x40,0x40,0x40,0x40},
    {0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},
    {0x46,0x49,0x49,0x49,0x31},{0x01,0x01,0x7F,0x01,0x01},{0x3F,0x40,0x40,0x40,0x3F},
    {0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},{0x63,0x14,0x08,0x14,0x63},
    {0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43}
};

static int i2c_wait(uint32_t flag)
{
    uint32_t t = 100000;
    while (!(I2C1->SR1 & flag)) {
        if (--t == 0) return 0;
    }
    return 1;
}

static void i2c_send(uint8_t ctrl, const uint8_t *d, uint16_t n)
{
    uint32_t t = 100000;
    while ((I2C1->SR2 & I2C_SR2_BUSY) && --t) { }

    I2C1->CR1 |= I2C_CR1_START;
    if (!i2c_wait(I2C_SR1_SB)) goto fail;

    I2C1->DR = (uint8_t)(OLED_ADDR << 1);
    if (!i2c_wait(I2C_SR1_ADDR)) goto fail;
    (void)I2C1->SR2;

    I2C1->DR = ctrl;
    for (uint16_t i = 0; i < n; i++) {
        if (!i2c_wait(I2C_SR1_TXE)) goto fail;
        I2C1->DR = d[i];
    }
    if (!i2c_wait(I2C_SR1_BTF)) goto fail;
    I2C1->CR1 |= I2C_CR1_STOP;
    return;

fail:
    I2C1->CR1 |= I2C_CR1_STOP;
    I2C1->SR1 &= ~I2C_SR1_AF;
}

static void oled_init(void)
{
    static const uint8_t init[] = {
        0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40, 0x8D, 0x14,
        0x20, 0x00, 0xA1, 0xC8, 0xDA, 0x12, 0x81, 0xCF, 0xD9, 0xF1,
        0xDB, 0x40, 0xA4, 0xA6, 0xAF
    };
    delay_ms(100);
    i2c_send(0x00, init, sizeof init);
}

static void oled_update(void)
{
    static const uint8_t win[] = { 0x21, 0, 127, 0x22, 0, 7 };
    i2c_send(0x00, win, sizeof win);
    i2c_send(0x40, oled_buf, sizeof oled_buf);
}

static void oled_clear(void)
{
    for (int i = 0; i < 1024; i++) oled_buf[i] = 0;
}

static void oled_pixel(int x, int y, uint8_t on)
{
    if (x < 0 || x > 127 || y < 0 || y > 63) return;
    if (on) oled_buf[x + (y >> 3) * 128] |=  (uint8_t)(1U << (y & 7));
    else    oled_buf[x + (y >> 3) * 128] &= (uint8_t)~(1U << (y & 7));
}

static void oled_fill(int x, int y, int w, int h, uint8_t on)
{
    for (int j = 0; j < h; j++)
        for (int i = 0; i < w; i++)
            oled_pixel(x + i, y + j, on);
}

static void oled_text(int x, int y, const char *s, int sc, uint8_t on)
{
    for (; *s; s++, x += 6 * sc) {
        const uint8_t *g;
        if (*s >= '0' && *s <= '9')      g = FONT[*s - '0'];
        else if (*s >= 'A' && *s <= 'Z') g = FONT[10 + *s - 'A'];
        else continue;
        for (int c = 0; c < 5; c++)
            for (int r = 0; r < 7; r++)
                if (g[c] & (1U << r))
                    oled_fill(x + c * sc, y + r * sc, sc, sc, on);
    }
}

static void oled_num(int x, int y, unsigned n, int sc, uint8_t on)
{
    char b[6];
    int i = 5;
    b[i] = 0;
    do { b[--i] = (char)('0' + n % 10U); n /= 10U; } while (n && i > 0);
    oled_text(x, y, &b[i], sc, on);
}

static void draw(uint8_t level, const char *msg, int active)
{
    oled_clear();
    oled_text(0, 0, "LEVEL", 2, 1);
    oled_num(72, 0, level, 2, 1);
    oled_text(0, 24, msg, 1, 1);
    oled_text(80, 24, "SPEED", 1, 1);
    oled_num(116, 24, speed, 1, 1);

    for (int i = 0; i < 4; i++) {
        int  x = 4 + i * 31;
        char n[2] = { (char)('1' + i), 0 };
        oled_fill(x, 40, 26, 22, 1);
        if (i == active) {
            oled_text(x + 10, 47, n, 1, 0);
        } else {
            oled_fill(x + 1, 41, 24, 20, 0);
            oled_text(x + 10, 47, n, 1, 1);
        }
    }
    oled_update();
}

/* game */

static void flash(uint8_t i, uint32_t ms, uint8_t level, const char *msg)
{
    led_set(i, 255);
    buzzer(TONE[i]);
    draw(level, msg, i);
    delay_ms(ms);
    led_set(i, 0);
    buzzer(0);
    draw(level, msg, -1);
}

static void fade_all(void)
{
    for (int v = 0; v <= 255; v += 5) { led_all((uint8_t)v); delay_ms(4); }
    for (int v = 255; v >= 0; v -= 5) { led_all((uint8_t)v); delay_ms(4); }
    led_all(0);
}

static void menu(void)
{
    oled_clear();
    oled_text(4, 8, "SIMON SAYS", 2, 1);
    oled_text(28, 34, "PRESS BUTTON", 1, 1);

    uint32_t last = 0;
    btn = -1;
    accept = 1;
    while (btn < 0) {
        uint32_t t = millis() >> 2;
        for (uint8_t i = 0; i < 4; i++) {
            uint32_t ph = (t + i * 128U) & 0x1FFU;
            led_set(i, (uint8_t)(ph < 256U ? ph : 511U - ph));
        }

        /* speed diatur dari pot sebelum main */
        if (millis() - last >= 200U || last == 0) {
            last = millis();
            speed = read_speed();
            oled_fill(0, 50, 128, 8, 0);
            oled_text(43, 50, "SPEED", 1, 1);
            oled_num(79, 50, speed, 1, 1);
            oled_update();
        }
        delay_ms(10);
    }
    speed = read_speed();
    seed ^= millis() * 2654435761U;
    if (seed == 0) seed = 1;
    led_all(0);
    wait_release();
}

static void show_sequence(uint8_t level)
{
    accept = 0;
    draw(level, "WATCH", -1);
    delay_ms(600);

    uint32_t on = 700U - (uint32_t)(speed - 1U) * 550U / 8U;   /* 700..150 ms */

    for (uint8_t i = 0; i < level; i++) {
        flash(seq[i], on, level, "WATCH");
        delay_ms(on / 2U + 50U);
    }
}

/* 0 benar, 1 salah, 2 timeout */
static int get_input(uint8_t level)
{
    draw(level, "YOUR TURN", -1);

    for (uint8_t i = 0; i < level; i++) {
        btn = -1;
        accept = 1;
        timeout_start();
        while (btn < 0 && !timed_out) __WFI();
        accept = 0;
        timeout_stop();

        if (btn < 0) return 2;

        uint8_t b = (uint8_t)btn;
        flash(b, 200, level, "YOUR TURN");
        if (b != seq[i]) return 1;
        wait_release();
    }
    return 0;
}

static void game_over(uint8_t score, const char *msg)
{
    oled_clear();
    oled_text(10, 0, "GAME OVER", 2, 1);
    oled_text(0, 24, msg, 1, 1);
    oled_text(16, 44, "SCORE", 2, 1);
    oled_num(88, 44, score, 2, 1);
    oled_update();

    buzzer(150);
    for (int k = 0; k < 3; k++) {
        led_all(255); delay_ms(200);
        led_all(0);   delay_ms(200);
    }
    buzzer(0);
    delay_ms(2500);
}

static void play(void)
{
    for (uint8_t level = 1; level <= MAX_LEVEL; level++) {
        seq[level - 1] = (uint8_t)(rnd() & 3U);

        show_sequence(level);
        int r = get_input(level);

        if (r == 1) { game_over((uint8_t)(level - 1), "WRONG BUTTON"); return; }
        if (r == 2) { game_over((uint8_t)(level - 1), "TIME OUT");     return; }

        draw(level, "GOOD", -1);
        buzzer(660);
        fade_all();
        buzzer(0);
        delay_ms(300);
    }
    game_over(MAX_LEVEL, "YOU WIN");
}

/* init */

static void pin_af(GPIO_TypeDef *g, int pin, int af)
{
    g->MODER &= ~(3U << (pin * 2));
    g->MODER |=  (2U << (pin * 2));
    g->AFR[pin >> 3] &= ~(0xFU << ((pin & 7) * 4));
    g->AFR[pin >> 3] |=  ((uint32_t)af << ((pin & 7) * 4));
}

static void gpio_init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    (void)RCC->APB2ENR;

    /* tombol, input pull-up */
    GPIOA->MODER &= ~(GPIO_MODER_MODER1 | GPIO_MODER_MODER2 |
                      GPIO_MODER_MODER3 | GPIO_MODER_MODER4);
    GPIOA->PUPDR |= GPIO_PUPDR_PUPDR1_0 | GPIO_PUPDR_PUPDR2_0 |
                    GPIO_PUPDR_PUPDR3_0 | GPIO_PUPDR_PUPDR4_0;

    /* pot, analog */
    GPIOA->MODER |= GPIO_MODER_MODER5;

    /* LED, AF2 */
    pin_af(GPIOA, 6, 2);
    pin_af(GPIOA, 7, 2);
    pin_af(GPIOB, 0, 2);
    pin_af(GPIOB, 1, 2);

    /* buzzer, AF1 */
    pin_af(GPIOA, 8, 1);

    /* I2C1, AF4 open drain */
    pin_af(GPIOB, 6, 4);
    pin_af(GPIOB, 7, 4);
    GPIOB->OTYPER  |= GPIO_OTYPER_OT6 | GPIO_OTYPER_OT7;
    GPIOB->PUPDR   |= GPIO_PUPDR_PUPDR6_0 | GPIO_PUPDR_PUPDR7_0;
    GPIOB->OSPEEDR |= GPIO_OSPEEDER_OSPEEDR6 | GPIO_OSPEEDER_OSPEEDR7;
}

static void exti_init(void)
{
    SYSCFG->EXTICR[0] &= ~(SYSCFG_EXTICR1_EXTI1 | SYSCFG_EXTICR1_EXTI2 | SYSCFG_EXTICR1_EXTI3);
    SYSCFG->EXTICR[1] &= ~SYSCFG_EXTICR2_EXTI4;

    EXTI->FTSR |= BTN_MASK;
    EXTI->RTSR &= ~BTN_MASK;
    EXTI->PR    = BTN_MASK;
    EXTI->IMR  |= BTN_MASK;

    nvic_enable(EXTI1_IRQn, 1);
    nvic_enable(EXTI2_IRQn, 1);
    nvic_enable(EXTI3_IRQn, 1);
    nvic_enable(EXTI4_IRQn, 1);
}

static void timers_init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN | RCC_APB1ENR_TIM4EN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    (void)RCC->APB2ENR;

    /* TIM2 1 ms */
    TIM2->PSC  = 15;
    TIM2->ARR  = 999;
    TIM2->EGR  = TIM_EGR_UG;
    TIM2->SR   = 0;
    TIM2->DIER = TIM_DIER_UIE;
    TIM2->CR1  = TIM_CR1_CEN;
    nvic_enable(TIM2_IRQn, 2);

    /* TIM4 5 s, one pulse */
    TIM4->PSC  = 15999;
    TIM4->ARR  = TIMEOUT_MS - 1;
    TIM4->EGR  = TIM_EGR_UG;
    TIM4->SR   = 0;
    TIM4->DIER = TIM_DIER_UIE;
    TIM4->CR1  = TIM_CR1_OPM;
    nvic_enable(TIM4_IRQn, 2);

    /* TIM3 PWM LED */
    TIM3->PSC   = 15;
    TIM3->ARR   = 254;
    TIM3->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE |
                  TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2PE;
    TIM3->CCMR2 = TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3M_1 | TIM_CCMR2_OC3PE |
                  TIM_CCMR2_OC4M_2 | TIM_CCMR2_OC4M_1 | TIM_CCMR2_OC4PE;
    TIM3->CCER  = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
    TIM3->EGR   = TIM_EGR_UG;
    TIM3->CR1   = TIM_CR1_ARPE | TIM_CR1_CEN;

    /* TIM1 PWM buzzer */
    TIM1->PSC   = 15;
    TIM1->ARR   = 999;
    TIM1->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE;
    TIM1->CCER  = TIM_CCER_CC1E;
    TIM1->CCR1  = 0;
    TIM1->BDTR  = TIM_BDTR_MOE;
    TIM1->EGR   = TIM_EGR_UG;
    TIM1->CR1   = TIM_CR1_ARPE | TIM_CR1_CEN;
}

static void adc_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    (void)RCC->APB2ENR;

    ADC1->SMPR2 |= ADC_SMPR2_SMP5_1 | ADC_SMPR2_SMP5_0;
    ADC1->SQR1  &= ~ADC_SQR1_L;
    ADC1->SQR3   = 5;
    ADC1->CR2    = ADC_CR2_ADON;
    delay_ms(2);
}

static void i2c_init(void)
{
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
    (void)RCC->APB1ENR;

    I2C1->CR1   = 0;
    I2C1->CR2   = 16;
    I2C1->CCR   = I2C_CCR_FS | 14;
    I2C1->TRISE = 5;
    I2C1->CR1   = I2C_CR1_PE;
}

#if TEST_MODE
static void hw_test(void)
{
    for (uint8_t i = 0; i < 4; i++) {
        oled_clear();
        oled_text(0, 0, "TES LED", 2, 1);
        oled_num(50, 24, (unsigned)(i + 1), 5, 1);
        oled_update();
        led_set(i, 255);
        buzzer(TONE[i]);
        delay_ms(1200);
        led_set(i, 0);
        buzzer(0);
    }

    while (1) {
        uint8_t down[4] = { 0, 0, 0, 0 };
        for (int i = 0; i < 4; i++) {
            if (!(GPIOA->IDR & (2U << i))) down[BTN_MAP[i]] = 1;
        }

        oled_clear();
        oled_text(0, 0, "TES TOMBOL", 2, 1);
        for (int i = 0; i < 4; i++) {
            int  x = 4 + i * 31;
            char n[2] = { (char)('1' + i), 0 };
            led_set((uint8_t)i, down[i] ? 255 : 0);
            oled_fill(x, 30, 26, 22, 1);
            if (down[i]) {
                oled_text(x + 10, 37, n, 1, 0);
            } else {
                oled_fill(x + 1, 31, 24, 20, 0);
                oled_text(x + 10, 37, n, 1, 1);
            }
        }
        oled_update();
    }
}
#endif

int main(void)
{
    gpio_init();
    timers_init();
    exti_init();
    adc_init();
    i2c_init();
    oled_init();

#if TEST_MODE
    hw_test();
#endif

    while (1) {
        menu();
        play();
    }
}
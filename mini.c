/*
 * Banana Ripening Classifier - LPC1768 / ALS-SDA-ARMCTXM3-01
 * Keil uVision 4, single-file mini.c
 *
 * TCS34725: SDA=P0.19 (CNC-5), SCL=P0.20 (CNC-6)
 * DHT22: DATA=P0.21 (CNC-7)
 * LCD per Lab Manual Lab 9: D4-D7=P0.23-P0.26, RS=P0.27, EN=P0.28.
 * LCD setup: CND-to-CNAD cable, JP16 and JP5 shorted, contrast via POT3.
 *
 * NOTE: colour thresholds are provisional and must be calibrated on actual
 * banana samples. Day estimates are engineering rules, not guaranteed biology.
 * I2C needs pull-ups to 3.3 V; never pull LPC1768 GPIO up to 5 V.
 */

#include <LPC17xx.h>
#include <stdint.h>
#include <stdio.h>

#define SDA_PIN 19U
#define SCL_PIN 20U
#define DHT_PIN 21U

#define LED_G 20U
#define LED_Y 21U
#define LED_R 28U

#define LCD_D4 23U
#define LCD_D5 24U
#define LCD_D6 25U
#define LCD_D7 26U
#define LCD_RS 27U
#define LCD_EN 28U

#define TCS_ADDR 0x29U
#define TCS_CMD  0x80U
#define TCS_AUTO 0x20U

#define REG_ENABLE 0x00U
#define REG_ATIME  0x01U
#define REG_ID     0x12U
#define REG_CLEAR  0x14U
#define REG_RED    0x16U
#define REG_GREEN  0x18U
#define REG_BLUE   0x1AU

/* Provisional colour thresholds: calibrate with real samples. */
#define GREEN_DOMINANCE_PERCENT 110U
#define YELLOW_RG_MIN_PERCENT    80U
#define YELLOW_RG_MAX_PERCENT   140U
#define BLUE_LOW_PERCENT         75U
#define DARK_CLEAR_THRESHOLD   650U

/* Debugger-visible sensor readings and status flags. */
volatile uint16_t tcs_red, tcs_green, tcs_blue, tcs_clear;
volatile uint8_t tcs_id, tcs_ok, dht_ok, test_status;
volatile float dht_temperature, dht_humidity;
volatile uint8_t ripeness_stage;
/* 0=unclear/error, 1=unripe, 2=ripe, 3=overripe */
volatile int8_t estimated_days;
/* -1 means no reliable estimate */

static uint32_t cpu_hz = 100000000U;

/* ============================================================
   TIMING
   ============================================================ */

static void timing_init(void)
{
    SystemCoreClockUpdate();

    if (SystemCoreClock != 0U)
        cpu_hz = SystemCoreClock;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t cycles = (cpu_hz / 1000000U) * us;

    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U)
    {
        while ((uint32_t)(DWT->CYCCNT - start) < cycles)
        {
        }
    }
    else
    {
        volatile uint32_t n;

        while (us--)
        {
            for (n = 0U; n < 25U; n++)
                __NOP();
        }
    }
}

static void delay_ms(uint32_t ms)
{
    while (ms--)
        delay_us(1000U);
}

/* ============================================================
   GPIO
   ============================================================ */

static void pin_function(uint8_t pin, uint8_t fn)
{
    uint32_t shift = (uint32_t)(pin & 15U) * 2U;
    volatile uint32_t *reg;

    if (pin < 16U)
        reg = &LPC_PINCON->PINSEL0;
    else
        reg = &LPC_PINCON->PINSEL1;

    *reg = (*reg & ~(3UL << shift)) |
           ((uint32_t)(fn & 3U) << shift);
}

static void gpio0_out(uint8_t pin)
{
    pin_function(pin, 0U);
    LPC_GPIO0->FIODIR |= 1UL << pin;
}

static void gpio0_in(uint8_t pin)
{
    pin_function(pin, 0U);
    LPC_GPIO0->FIODIR &= ~(1UL << pin);
}

static void line_low(uint8_t pin)
{
    LPC_GPIO0->FIOCLR = 1UL << pin;
    LPC_GPIO0->FIODIR |= 1UL << pin;
}

static void line_release(uint8_t pin)
{
    /* Release an open-drain style signal by switching to input. */
    LPC_GPIO0->FIODIR &= ~(1UL << pin);
}

static uint8_t line_read(uint8_t pin)
{
    return (uint8_t)((LPC_GPIO0->FIOPIN >> pin) & 1UL);
}

static void gpio_init(void)
{
    gpio0_in(SDA_PIN);
    gpio0_in(SCL_PIN);
    gpio0_in(DHT_PIN);

    /* P0.19-P0.21: neither internal pull-up nor pull-down. */
    LPC_PINCON->PINMODE1 &= ~((3UL << 6) |
                              (3UL << 8) |
                              (3UL << 10));

    LPC_PINCON->PINMODE1 |= ((2UL << 6) |
                             (2UL << 8) |
                             (2UL << 10));
}

static void leds_init(void)
{
    /* P1.20 and P1.21 use PINSEL3; P1.28 uses PINSEL4. */
    LPC_PINCON->PINSEL3 &= ~((3UL << 8) | (3UL << 10));
    LPC_PINCON->PINSEL4 &= ~(3UL << 24);

    LPC_GPIO1->FIODIR |= (1UL << LED_G) |
                         (1UL << LED_Y) |
                         (1UL << LED_R);

    LPC_GPIO1->FIOCLR = (1UL << LED_G) |
                        (1UL << LED_Y) |
                        (1UL << LED_R);
}

static void leds_show(uint8_t stage)
{
    LPC_GPIO1->FIOCLR = (1UL << LED_G) |
                        (1UL << LED_Y) |
                        (1UL << LED_R);

    if (stage == 1U)
        LPC_GPIO1->FIOSET = 1UL << LED_G;
    else if (stage == 2U)
        LPC_GPIO1->FIOSET = 1UL << LED_Y;
    else if (stage == 3U)
        LPC_GPIO1->FIOSET = 1UL << LED_R;
}

/* ============================================================
   LCD - 4-BIT INTERFACE
   ============================================================ */

#define LCD_DATA_MASK ((1UL << LCD_D4) | \
                       (1UL << LCD_D5) | \
                       (1UL << LCD_D6) | \
                       (1UL << LCD_D7))

#define LCD_CTRL_MASK ((1UL << LCD_RS) | (1UL << LCD_EN))

static void lcd_gpio_init(void)
{
    uint8_t p;

    for (p = LCD_D4; p <= LCD_EN; p++)
        gpio0_out(p);

    LPC_GPIO0->FIOCLR = LCD_DATA_MASK | LCD_CTRL_MASK;
}

static void lcd_pulse(void)
{
    LPC_GPIO0->FIOSET = 1UL << LCD_EN;
    delay_us(2U);

    LPC_GPIO0->FIOCLR = 1UL << LCD_EN;
    delay_us(50U);
}

static void lcd_nibble(uint8_t n)
{
    LPC_GPIO0->FIOCLR = LCD_DATA_MASK;

    if (n & 1U)
        LPC_GPIO0->FIOSET = 1UL << LCD_D4;

    if (n & 2U)
        LPC_GPIO0->FIOSET = 1UL << LCD_D5;

    if (n & 4U)
        LPC_GPIO0->FIOSET = 1UL << LCD_D6;

    if (n & 8U)
        LPC_GPIO0->FIOSET = 1UL << LCD_D7;

    lcd_pulse();
}

static void lcd_byte(uint8_t v, uint8_t data)
{
    if (data)
        LPC_GPIO0->FIOSET = 1UL << LCD_RS;
    else
        LPC_GPIO0->FIOCLR = 1UL << LCD_RS;

    lcd_nibble(v >> 4);
    lcd_nibble(v & 0x0FU);

    if (!data && (v == 0x01U || v == 0x02U))
        delay_ms(2U);
}

static void lcd_cmd(uint8_t v)
{
    lcd_byte(v, 0U);
}

static void lcd_init(void)
{
    delay_ms(40U);

    LPC_GPIO0->FIOCLR = LCD_CTRL_MASK;

    /* Standard HD44780 4-bit startup sequence. */
    lcd_nibble(3U);
    delay_ms(5U);

    lcd_nibble(3U);
    delay_us(150U);

    lcd_nibble(3U);
    delay_us(150U);

    lcd_nibble(2U);
    delay_us(150U);

    lcd_cmd(0x28U); /* 4-bit, two lines */
    lcd_cmd(0x0CU); /* Display on, cursor off */
    lcd_cmd(0x06U); /* Increment cursor */
    lcd_cmd(0x01U); /* Clear display */

    delay_ms(2U);
}

static void lcd_goto(uint8_t row, uint8_t col)
{
    lcd_cmd((uint8_t)(0x80U |
           (row ? 0x40U : 0U) | col));
}

static void lcd_line(uint8_t row, const char *s)
{
    uint8_t i = 0U;

    lcd_goto(row, 0U);

    while (*s && i < 16U)
    {
        lcd_byte((uint8_t)*s++, 1U);
        i++;
    }

    while (i++ < 16U)
        lcd_byte(' ', 1U);
}

/* ============================================================
   BIT-BANGED I2C - TCS34725
   ============================================================ */

static void i2c_start(void)
{
    line_release(SDA_PIN);
    line_release(SCL_PIN);
    delay_us(5U);

    line_low(SDA_PIN);
    delay_us(5U);

    line_low(SCL_PIN);
    delay_us(5U);
}

static void i2c_stop(void)
{
    line_low(SDA_PIN);
    delay_us(5U);

    line_release(SCL_PIN);
    delay_us(5U);

    line_release(SDA_PIN);
    delay_us(5U);
}

static uint8_t i2c_write(uint8_t v)
{
    uint8_t i;
    uint8_t ack;

    for (i = 0U; i < 8U; i++)
    {
        if (v & 0x80U)
            line_release(SDA_PIN);
        else
            line_low(SDA_PIN);

        delay_us(3U);

        line_release(SCL_PIN);
        delay_us(5U);

        line_low(SCL_PIN);
        delay_us(3U);

        v <<= 1;
    }

    line_release(SDA_PIN);
    delay_us(3U);

    line_release(SCL_PIN);
    delay_us(5U);

    ack = (uint8_t)(line_read(SDA_PIN) == 0U);

    line_low(SCL_PIN);
    delay_us(3U);

    return ack;
}

static uint8_t i2c_read(uint8_t ack_after)
{
    uint8_t i;
    uint8_t v = 0U;

    line_release(SDA_PIN);

    for (i = 0U; i < 8U; i++)
    {
        v <<= 1;

        line_release(SCL_PIN);
        delay_us(5U);

        if (line_read(SDA_PIN))
            v |= 1U;

        line_low(SCL_PIN);
        delay_us(3U);
    }

    if (ack_after)
        line_low(SDA_PIN);
    else
        line_release(SDA_PIN);

    delay_us(3U);

    line_release(SCL_PIN);
    delay_us(5U);

    line_low(SCL_PIN);
    line_release(SDA_PIN);

    return v;
}

static uint8_t tcs_write_reg(uint8_t reg, uint8_t value)
{
    uint8_t ok = 1U;

    i2c_start();

    ok &= i2c_write(TCS_ADDR << 1);
    ok &= i2c_write(TCS_CMD | reg);
    ok &= i2c_write(value);

    i2c_stop();

    return ok;
}


static uint8_t tcs_read_reg(uint8_t reg, uint8_t *value)
{
    uint8_t ok;

    i2c_start();

    ok = i2c_write(TCS_ADDR << 1);
    if (!ok)
    {
        i2c_stop();
        tcs_id = 0xA1U;
        return 0U;
    }

    ok = i2c_write(TCS_CMD | reg);
    if (!ok)
    {
        i2c_stop();
        tcs_id = 0xA2U;
        return 0U;
    }

    i2c_start();

    ok = i2c_write((TCS_ADDR << 1) | 1U);
    if (!ok)
    {
        i2c_stop();
        tcs_id = 0xA3U;
        return 0U;
    }

    *value = i2c_read(0U);

    i2c_stop();

    return 1U;
}


static uint8_t tcs_read_word(uint8_t reg, uint16_t *value)
{
    uint8_t ok = 1U;
    uint8_t lo;
    uint8_t hi;

    i2c_start();

    ok &= i2c_write(TCS_ADDR << 1);
    ok &= i2c_write(TCS_CMD | TCS_AUTO | reg);

    i2c_start();

    ok &= i2c_write((TCS_ADDR << 1) | 1U);

    lo = i2c_read(1U);
    hi = i2c_read(0U);

    i2c_stop();

    *value = (uint16_t)(((uint16_t)hi << 8) | lo);

    return ok;
}

static uint8_t tcs_init(void)
{
    uint8_t id = 0U;

    delay_ms(5U);

    if (!tcs_read_reg(REG_ID, &id))
        return 0U;

    tcs_id = id;

    /* Common TCS34725 ID is 0x44; compatible variants may differ. */
    if (id != 0x44U && id != 0x4DU && id != 0x10U)
        return 0U;

    if (!tcs_write_reg(REG_ENABLE, 0x01U))
        return 0U;

    delay_ms(3U);

    if (!tcs_write_reg(REG_ATIME, 0xD5U))
        return 0U;

    if (!tcs_write_reg(REG_ENABLE, 0x03U))
        return 0U;

    delay_ms(120U);

    return 1U;
}

static uint8_t tcs_read_rgbc(void)
{
    uint16_t c, r, g, b;

    if (!tcs_read_word(REG_CLEAR, &c))
        return 0U;

    if (!tcs_read_word(REG_RED, &r))
        return 0U;

    if (!tcs_read_word(REG_GREEN, &g))
        return 0U;

    if (!tcs_read_word(REG_BLUE, &b))
        return 0U;

    if ((c | r | g | b) == 0U)
        return 0U;

    tcs_clear = c;
    tcs_red = r;
    tcs_green = g;
    tcs_blue = b;

    return 1U;
}

/* ============================================================
   DHT22 TEMPERATURE AND HUMIDITY
   ============================================================ */

static uint8_t wait_level(uint8_t level, uint32_t timeout)
{
    while (line_read(DHT_PIN) != level)
    {
        if (timeout == 0U)
            return 0U;

        timeout--;
        delay_us(1U);
    }

    return 1U;
}

static uint8_t dht_read(void)
{
    uint8_t d[5] = {0U, 0U, 0U, 0U, 0U};
    uint8_t i, j;
    uint16_t rh, rt;

    /* Host start signal: hold DATA low for at least 1 ms. */
    line_low(DHT_PIN);
    delay_ms(2U);

    line_release(DHT_PIN);
    delay_us(30U);

    /* Sensor response: low, high, then data-start low. */
    if (!wait_level(0U, 120U))
        return 0U;

    if (!wait_level(1U, 120U))
        return 0U;

    if (!wait_level(0U, 120U))
        return 0U;

    for (i = 0U; i < 5U; i++)
    {
        for (j = 0U; j < 8U; j++)
        {
            if (!wait_level(1U, 100U))
                return 0U;

            /* Sample during the high pulse. */
            delay_us(35U);

            d[i] <<= 1;

            if (line_read(DHT_PIN))
                d[i] |= 1U;

            if (!wait_level(0U, 100U))
                return 0U;
        }
    }

    /* Validate the DHT22 checksum. */
    if ((uint8_t)(d[0] + d[1] + d[2] + d[3]) != d[4])
        return 0U;

    rh = (uint16_t)(((uint16_t)d[0] << 8) | d[1]);

    rt = (uint16_t)(((uint16_t)(d[2] & 0x7FU) << 8) |
                    d[3]);

    dht_humidity = (float)rh / 10.0f;
    dht_temperature = (float)rt / 10.0f;

    if (d[2] & 0x80U)
        dht_temperature = -dht_temperature;

    if (dht_humidity > 100.0f ||
        dht_temperature > 80.0f ||
        dht_temperature < -40.0f)
        return 0U;

    return 1U;
}

/* ============================================================
   RIPENESS CLASSIFICATION
   ============================================================ */

static uint8_t classify_ripeness(void)
{
    uint32_t r = tcs_red;
    uint32_t g = tcs_green;
    uint32_t b = tcs_blue;
    uint32_t c = tcs_clear;
    uint32_t rg;

    if (!tcs_ok || (r + g + b) == 0U)
        return 0U;

    /*
     * Provisional CLEAR thresholds from the user's measurements:
     * black overripe area: about 150-400;
     * no banana: about 450-600;
     * green banana: about 700-1000;
     * yellow/ripe banana: about 1000-3100.
     *
     * These values depend on lighting and sensor distance; recalibrate
     * if those conditions change.
     */
    if (c <= 400U)
        return 3U;  /* Dark/black area: likely overripe */

    if (c < 650U)
        return 0U;  /* Likely no banana / unclear */

    /*
     * RGB heuristic for samples with a higher CLEAR reading:
     * Green-dominant -> unripe.
     * Yellow-like RGB balance with low blue -> ripe.
     * Red-dominant RGB -> possible overripe.
     * These are provisional thresholds, not biological boundaries.
     */
    if (g * 100U > r * GREEN_DOMINANCE_PERCENT)
        return 1U;

    rg = r + g;

    if (rg != 0U &&
        r * 100U >= g * YELLOW_RG_MIN_PERCENT &&
        r * 100U <= g * YELLOW_RG_MAX_PERCENT &&
        b * 200U < rg * BLUE_LOW_PERCENT)
        return 2U;

    /* Estimated overripe/brown colour: red clearly exceeds green. */
    if (r > g && (r - g) > g / 4U)
        return 3U;

    /* Ambiguous colour: don't claim a stage with confidence. */
    return 0U;
}

/* ============================================================
   TEMPERATURE-BASED DAY ESTIMATION
   ============================================================ */

static int8_t estimate_days(uint8_t stage, float temp)
{
    if (stage == 2U)
        return 0; /* Ripe */

    if (stage == 3U)
        return 0; /* Overripe; display shows OVERRIPE */

    if (stage != 1U)
        return -1;

    if (temp < 12.0f || temp > 35.0f)
        return -1;

    if (temp < 18.0f)
        return 5;

    if (temp < 25.0f)
        return 4;

    if (temp < 30.0f)
        return 3;

    return 2; /* 30°C through 35°C inclusive */
}

/* ============================================================
   LCD STATUS
   ============================================================ */

static void lcd_show(void)
{
    char line[17];

    if (dht_ok)
    {
        /*
         * Integer formatting avoids requiring floating-point printf
         * support in Keil's C library.
         */
        (void)snprintf(line, sizeof(line), "T:%2dC H:%2d%%",
                       (int)dht_temperature,
                       (int)(dht_humidity + 0.5f));
    }
    else
    {
        (void)snprintf(line, sizeof(line), "TEMP/HUM: ERROR");
    }

    lcd_line(0U, line);

    if (!tcs_ok)
    {
        (void)snprintf(line, sizeof(line), "TCS ID: 0x%02X",
                   (unsigned int)tcs_id);
        lcd_line(1U, line);
        return;
    }

    if (ripeness_stage == 0U)
    {
        lcd_line(1U, "COLOR: UNCLEAR");
        return;
    }

    if (ripeness_stage == 2U)
    {
        lcd_line(1U, "RIPE - 0 DAYS");
        return;
    }

    if (ripeness_stage == 3U)
    {
        lcd_line(1U, "OVERRIPE");
        return;
    }

    /* Stage is unripe from here onward. */
    if (!dht_ok)
    {
        lcd_line(1U, "UNRIPE - NO EST");
        return;
    }

    if (dht_temperature < 12.0f)
    {
        lcd_line(1U, "TEMP TOO LOW");
        return;
    }

    if (dht_temperature > 35.0f)
    {
        lcd_line(1U, "TEMP TOO HIGH");
        return;
    }

    if (estimated_days == 5)
        lcd_line(1U, "UNRIPE - ~5 DAYS");
    else if (estimated_days == 4)
        lcd_line(1U, "UNRIPE - ~4 DAYS");
    else if (estimated_days == 3)
        lcd_line(1U, "UNRIPE - ~3 DAYS");
    else if (estimated_days == 2)
        lcd_line(1U, "UNRIPE - ~2 DAYS");
    else
        lcd_line(1U, "UNRIPE - NO EST");
}

/* ============================================================
   MAIN
   ============================================================ */

int main(void)
{
    SystemInit();
    timing_init();

    gpio_init();
    leds_init();

    lcd_gpio_init();
    lcd_init();

    lcd_line(0U, "BANANA CLASSIFIER");
    lcd_line(1U, "INITIALIZING...");
    delay_ms(1000U);

    tcs_ok = tcs_init();

    while (1)
    {
        /* Retry initialization if the colour sensor has failed. */
        if (!tcs_ok)
            tcs_ok = tcs_init();

        if (tcs_ok)
            tcs_ok = tcs_read_rgbc();

        /* DHT22 reading interval is approximately two seconds. */
        dht_ok = dht_read();

        if (tcs_ok && dht_ok)
            test_status = 1U;
        else if (!tcs_ok && !dht_ok)
            test_status = 4U;
        else if (!tcs_ok)
            test_status = 2U;
        else
            test_status = 3U;

        ripeness_stage = classify_ripeness();

        if (dht_ok)
            estimated_days = estimate_days(ripeness_stage,
                                            dht_temperature);
        else
            estimated_days = -1;

        leds_show(ripeness_stage);
        lcd_show();

        delay_ms(2000U);
    }
}
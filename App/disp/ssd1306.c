#include "ssd1306.h"

#include "board_hal.h"
#include "oled_graphics.h"

/* 168 MHz 下约 200 kHz SCL，SSD1306 上限 400 kHz */
#define I2C_DELAY_LOOPS 40U

#define CTRL_CMD  0x00U
#define CTRL_DATA 0x40U

static GPIO_TypeDef* s_port;
static uint16_t s_scl;
static uint16_t s_sda;
static uint8_t s_addr;

volatile uint8_t ssd1306_debug_state;

static const uint8_t init_seq[] = {
    0xAE,                                /* display off */
    0xD5, 0x80,                          /* clock div */
    0xA8, 0x3F,                          /* multiplex 64 */
    0xD3, 0x00,                          /* display offset */
    0x40,                                /* start line 0 */
    0x8D, 0x14,                          /* charge pump on */
    0x20, 0x00,                          /* horizontal addressing */
    0xA1,                                /* segment remap */
    0xC8,                                /* COM scan dec */
    0xDA, 0x12,                          /* COM pins */
    0x81, 0xCF,                          /* contrast */
    0xD9, 0xF1,                          /* pre-charge */
    0xDB, 0x40,                          /* VCOMH */
    0xA4,                                /* resume from RAM */
    0xA6,                                /* normal (not inverted) */
    0x2E,                                /* scroll off */
    0xAF,                                /* display on */
};

static void gpio_clock(GPIO_TypeDef* port) {
    if (port == GPIOA) {
        __HAL_RCC_GPIOA_CLK_ENABLE();
    } else if (port == GPIOB) {
        __HAL_RCC_GPIOB_CLK_ENABLE();
    } else if (port == GPIOC) {
        __HAL_RCC_GPIOC_CLK_ENABLE();
    } else if (port == GPIOD) {
        __HAL_RCC_GPIOD_CLK_ENABLE();
    } else if (port == GPIOE) {
        __HAL_RCC_GPIOE_CLK_ENABLE();
    } else if (port == GPIOF) {
        __HAL_RCC_GPIOF_CLK_ENABLE();
    } else if (port == GPIOG) {
        __HAL_RCC_GPIOG_CLK_ENABLE();
    }
}

static void i2c_delay(void) {
    for (volatile uint32_t i = 0U; i < I2C_DELAY_LOOPS; ++i) {
        __NOP();
    }
}

static void bus_use(GPIO_TypeDef* port, uint16_t scl, uint16_t sda) {
    GPIO_InitTypeDef gpio = {0};

    gpio_clock(port);
    gpio.Pin   = (uint32_t)(scl | sda);
    gpio.Mode  = GPIO_MODE_OUTPUT_OD;
    gpio.Pull  = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(port, &gpio);
    HAL_GPIO_WritePin(port, (uint16_t)(scl | sda), GPIO_PIN_SET);

    s_port = port;
    s_scl  = scl;
    s_sda  = sda;
    i2c_delay();
}

static void scl(bool high) {
    HAL_GPIO_WritePin(s_port, s_scl, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
static void sda(bool high) {
    HAL_GPIO_WritePin(s_port, s_sda, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}
static bool sda_read(void) { return HAL_GPIO_ReadPin(s_port, s_sda) == GPIO_PIN_SET; }

static bool i2c_start(void) {
    sda(true);
    i2c_delay();
    scl(true);
    i2c_delay();
    if (!sda_read()) {
        return false;                    /* SDA 被拉死，总线上可能没上拉或接反 */
    }
    sda(false);
    i2c_delay();
    scl(false);
    i2c_delay();
    return true;
}

static void i2c_stop(void) {
    sda(false);
    i2c_delay();
    scl(true);
    i2c_delay();
    sda(true);
    i2c_delay();
}

static bool i2c_byte(uint8_t v) {
    for (uint8_t i = 0U; i < 8U; ++i) {
        sda((v & 0x80U) != 0U);
        i2c_delay();
        scl(true);
        i2c_delay();
        scl(false);
        i2c_delay();
        v = (uint8_t)(v << 1U);
    }
    sda(true);
    i2c_delay();
    scl(true);
    i2c_delay();
    bool ack = !sda_read();
    scl(false);
    i2c_delay();
    return ack;
}

static bool send(uint8_t ctrl, const uint8_t* data, uint16_t len) {
    bool ok = i2c_start();
    ok      = ok && i2c_byte((uint8_t)(s_addr << 1U));
    ok      = ok && i2c_byte(ctrl);
    for (uint16_t i = 0U; ok && i < len; ++i) {
        ok = i2c_byte(data[i]);
    }
    i2c_stop();
    return ok;
}

static bool probe(uint8_t addr) {
    bool ok = i2c_start() && i2c_byte((uint8_t)(addr << 1U));
    i2c_stop();
    return ok;
}

bool ssd1306_init(void) {
    static const struct {
        GPIO_TypeDef* port;
        uint16_t scl;
        uint16_t sda;
    } buses[] = {
        {GPIOF, GPIO_PIN_0, GPIO_PIN_1}, /* H7 指示面板（实物就插这儿） */
        {GPIOF, GPIO_PIN_1, GPIO_PIN_0}, /* 同上，SCL/SDA 反接 */
        /* CN12(PC6/PC7) 和排针(PB6/PB7) 不探了：屏固定在 H7，多探两组白等几十 ms，
         * 而且 PC6/PC7 以前是串口屏的地盘，别去碰。 */
    };

    HAL_Delay(100U);

    for (uint8_t b = 0U; b < (uint8_t)(sizeof(buses) / sizeof(buses[0])); ++b) {
        bus_use(buses[b].port, buses[b].scl, buses[b].sda);
        HAL_Delay(10U);
        ssd1306_debug_state = (uint8_t)(1U + b);

        s_addr = 0U;
        if (probe(0x3C)) {
            s_addr = 0x3C;
        } else if (probe(0x3D)) {
            s_addr = 0x3D;
        } else {
            for (uint8_t a = 0x08U; a < 0x78U && s_addr == 0U; ++a) {
                if (probe(a)) {
                    s_addr = a;
                }
            }
        }
        if (s_addr == 0U) {
            continue;
        }

        ssd1306_debug_state = 20U;
        if (!send(CTRL_CMD, init_seq, (uint16_t)sizeof(init_seq))) {
            continue;
        }
        ssd1306_debug_state = 21U;
        oled_clear();
        ssd1306_update();
        ssd1306_debug_state = 22U;
        return true;
    }

    ssd1306_debug_state = 99U;                                            /* 一个地址都没 ACK */
    return false;
}

void ssd1306_update(void) {
    static const uint8_t window[] = {
        0x21, 0x00, 0x7F,                                                 /* 列 0..127 */
        0x22, 0x00, 0x07,                                                 /* 页 0..7 */
    };

    if (s_addr == 0U) {
        return;
    }
    if (!send(CTRL_CMD, window, (uint16_t)sizeof(window))) {
        return;
    }
    send(CTRL_DATA, oled_buffer(), (uint16_t)(OLED_W * OLED_PAGES));
}

uint8_t ssd1306_address(void) { return s_addr; }

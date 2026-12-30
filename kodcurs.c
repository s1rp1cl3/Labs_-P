/* main.c — цифровой измеритель температуры
 * МК К1921ВГ015, датчик BME280 (I2C), индикация TM1638
 */
#include "board.h"
#include "bme280.h"
#include "tm1638.h"
#include "filter.h"
 
volatile uint32_t ms_ticks  = 0;   /* счётчик мс */
volatile uint8_t  sec_flag  = 0;   /* флаг секунды */
static uint16_t   ms_in_sec = 0;
 
/* ---------- SysTick: дискрет реального времени 1 мс ---------- */
void SysTick_Handler(void)
{
    ms_ticks++;
    if (++ms_in_sec >= 1000) {
        ms_in_sec = 0;
        sec_flag = 1;
    }
}
 
/* ---------- Знакогенератор TM1638: биты 0..6 = A..G ---------- */
static const uint8_t digits[16] = {
    0x3F,0x06,0x5B,0x4F,0x66,0x6D,0x7D,0x07, /* 0..7 */
    0x7F,0x6F,0x77,0x7C,0x39,0x5E,0x79,0x71  /* 8..9,A..F */
};
#define SEG_MINUS 0x40
#define SEG_E     0x79
#define SEG_C     0x39
#define SEG_DOT   0x80   /* десятичная точка — бит 7 */
 
/* ---------- Вывод температуры на 8 индикаторов ---------- */
void display_temp(int32_t t01)          /* t01 — в 0.1 °C */
{
    uint8_t seg[16] = {0};
    uint8_t neg  = (t01 < 0);
    uint32_t v   = neg ? (uint32_t)(-t01) : (uint32_t)t01;
    uint32_t whole = v / 10;            /* целая часть */
    uint32_t frac  = v % 10;            /* десятые доли */
 
    seg[0]  = neg ? SEG_MINUS : 0x00;   /* знак */
    seg[2]  = digits[whole % 10];       /* единицы целой части */
    seg[3]  = digits[frac] | SEG_DOT;   /* десятые с точкой */
    seg[4]  = SEG_C;                    /* «C» */
    if (whole >= 10) seg[1] = digits[(whole / 10) % 10];
 
    tm1638_update(seg);
}
 
void show_error(void)
{
    uint8_t seg[16] = {0};
    seg[0] = SEG_E;
    tm1638_update(seg);
}
 
/* ---------- Главная программа ---------- */
int main(void)
{
    board_init();                       /* клоки, GPIO, SysTick, I2C */
    if (!bme280_init()) {               /* датчик не отвечает */
        show_error();
        for (;;) { __WFI(); }
    }
 
    for (;;) {
        if (sec_flag) {
            sec_flag = 0;
            int32_t t = bme280_read_temp();        /* 0.01 °C */
            int32_t f = ma_push((int16_t)(t / 10));/* 0.1 °C, фильтр */
            display_temp(f);
            led_toggle(0);                         /* индикация работы */
        }
        __WFI();                        /* сон до прерывания */
    }
}
/* filter.h — бегущее среднее */
#ifndef FILTER_H
#define FILTER_H
#include <stdint.h>
int32_t ma_push(int16_t x);
#endif
 
/* filter.c — бегущее среднее, окно W = 8 */
#include "filter.h"
#define W 8
static int16_t  buf[W];
static uint8_t  idx = 0;
static uint16_t cnt = 0;
static int32_t  sum = 0;
 
int32_t ma_push(int16_t x)
{
    sum -= buf[idx];
    buf[idx] = x;
    sum += x;
    idx = (uint8_t)((idx + 1) % W);
    if (cnt < W) cnt++;
    return (sum + (int32_t)(cnt >> 1)) / (int32_t)cnt; /* округление */
}
/* tm1638.c — драйвер модуля индикации (программный интерфейс) */
#include "board.h"
#include "tm1638.h"
 
#define PIN_CLK 2   /* PA2 */
#define PIN_DIO 3   /* PA3 */
#define PIN_STB 4   /* PA4 */
 
static void delay_short(void) { for (volatile int i = 0; i < 5; i++) {} }
 
static void stb(uint8_t lvl)   { gpio_write(PIN_STB, lvl); }
static void clk(uint8_t lvl)   { gpio_write(PIN_CLK, lvl); delay_short(); }
 
void tm1638_write_byte(uint8_t b)
{
    for (uint8_t i = 0; i < 8; i++) {
        clk(0);
        gpio_write(PIN_DIO, (b >> i) & 1);
        clk(1);
    }
}
 
void tm1638_update(const uint8_t *seg)
{
    stb(0); tm1638_write_byte(0x40); stb(1);   /* автоинкремент */
    stb(0); tm1638_write_byte(0xC0);           /* адрес 0 */
    for (uint8_t i = 0; i < 16; i++)
        tm1638_write_byte(seg[i]);
    stb(1);
    stb(0); tm1638_write_byte(0x89);           /* вкл, яркость 6 */
    stb(1);
}
 
void tm1638_init(void)
{
    stb(1); clk(1); gpio_write(PIN_DIO, 1);
    tm1638_update((const uint8_t[16]){0});     /* погасить индикацию */
}
/* bme280.c — драйвер датчика (упрощённый полный вариант) */
#include "board.h"
#include "bme280.h"
 
#define BME_ADDR      0x76
#define REG_CHIP_ID   0xD0
#define REG_CTRL_MEAS 0xF4
#define REG_STATUS    0xF3
#define REG_TEMP      0xFA
#define REG_CALIB     0x88
 
static uint16_t dig_T1;
static int16_t  dig_T2, dig_T3;
static int32_t  t_fine;
static uint16_t bus_timeout = 5000;
 
static uint8_t read_reg(uint8_t reg)
{
    uint8_t v;
    i2c_write(BME_ADDR, &reg, 1);
    i2c_read (BME_ADDR, &v, 1);
    return v;
}
static void write_reg(uint8_t reg, uint8_t val)
{
    uint8_t b[2] = { reg, val };
    i2c_write(BME_ADDR, b, 2);
}
 
uint8_t bme280_init(void)
{
    if (read_reg(REG_CHIP_ID) != 0x60) return 0;
    uint8_t c[6];
    i2c_cmd_read(BME_ADDR, REG_CALIB, c, 6);
    dig_T1 =  c[0] | (c[1] << 8);
    dig_T2 =  c[2] | (c[3] << 8);
    dig_T3 =  c[4] | (c[5] << 8);
    write_reg(REG_CTRL_MEAS, 0x00);       /* сон */
    return 1;
}
 
int32_t bme280_compensate_T(uint32_t adc_T)
{
    int64_t var1 = ((((int64_t)adc_T >> 3) -
                    ((int64_t)dig_T1 << 1)) * (int64_t)dig_T2) >> 11;
    int64_t var2 = (((((int64_t)adc_T >> 4) - (int64_t)dig_T1) *
                    (((int64_t)adc_T >> 4) - (int64_t)dig_T1)) >> 12) *
                    (int64_t)dig_T3 >> 14;
    t_fine = var1 + var2;
    return (t_fine * 5 + 128) >> 8;       /* 0.01 °C */
}
 
int32_t bme280_read_temp(void)
{
    uint8_t d[3], st;
    bus_timeout = 5000;
    write_reg(REG_CTRL_MEAS, 0x25);       /* forced, osrs_t=001 */
    do { st = read_reg(REG_STATUS); } while ((st & 0x08) && --bus_timeout);
    if (!bus_timeout) return -32768;      /* ошибка датчика */
    i2c_cmd_read(BME_ADDR, REG_TEMP, d, 3);
    uint32_t adc_T = ((uint32_t)d[0] << 12) |
                     ((uint32_t)d[1] << 4) | (d[2] >> 4);
    return bme280_compensate_T(adc_T);
}

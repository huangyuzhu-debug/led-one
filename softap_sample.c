/**
 * @file softap_sample.c
 * @brief 宠物窝环境监测（完整版）
 *   ① 手捂/哈气，OLED 上温湿度数字跟着变
 *   ② 按一下 USER 键切一档灯：红 -> 绿 -> 蓝 -> 灭，切完保持
 *   ③ 温/湿超阈值，蜂鸣器响；回落到阈值内停
 *   ④ 每 5 秒上报华为云 IoTDA（占位，填设备 id）
 *
 * 平台：WS63 fbb_ws63 SDK（LiteOS）· HiSpark Studio
 * 硬件：
 *   OLED  I2C1 SCL=15 SDA=16 地址0x3C（用项目自带 ssd1306.c，已验证能亮）
 *   传感器 SHT30=0x44 / AHT20=0x38（自动识别，优先 AHT20）
 *   板载三色灯 SK6812 DIN=GPIO5 模式4（单总线 GRB）
 *   蜂鸣器 GPIO09 模式1 PWM 通道1/组1
 *   USER 键 GPIO13 按下低电平
 *
 * ★ 整段覆盖 src/application/samples/wifi/softap_sample/softap_sample.c
 *   CMakeLists.txt 不用改（已编译 ssd1306.c / ssd1306_fonts.c）
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "common_def.h"
#include "soc_osal.h"
#include "osal_debug.h"
#include "app_init.h"
#include "errcode.h"
#include "pinctrl.h"
#include "gpio.h"
#include "i2c.h"
#include "pwm.h"
#include "tcxo.h"
#include "ssd1306.h"

/* ===================== ① 配置区（只改这里） ===================== */

/* I2C1：OLED + 传感器共用 */
#define PET_I2C_BUS_ID         1
#define PET_I2C_PIN_MODE       2
#define OLED_SCL_PIN          15
#define OLED_SDA_PIN          16
#define PET_I2C_BAUDRATE      400000

#define PET_SHT30_I2C_ADDR    0x44
#define PET_AHT20_I2C_ADDR    0x38

/* 板载 SK6812 单总线 DIN=GPIO5 */
#define SK_LED_PIN            5
#define SK_LED_MODE           4
#define SK_REG_HIGH           0x44028030
#define SK_REG_LOW            0x44028034

/* 蜂鸣器 GPIO09，PWM 通道1/组1 */
#define PET_BUZZER_PIN        9
#define BUZZER_PIN_MODE       1
#define BUZZER_PWM_CHANNEL    1
#define BUZZER_PWM_GROUP      1

/* USER 键 GPIO13，按下低电平 */
#define PET_BUTTON_GPIO      13
#define PET_GPIO_PIN_MODE    0

extern errcode_t uapi_tcxo_delay_count(uint16_t ticks_delay);

/* 报警阈值（×10，即 30.0℃ / 29.0℃，80.0% / 78.0%） */
#define TEMP_ALARM_TENTHS   300
#define TEMP_CLEAR_TENTHS   290
#define HUM_ALARM_TENTHS    800
#define HUM_CLEAR_TENTHS    780

#define PET_SAMPLE_PERIOD_MS   2000U
#define PET_REPORT_PERIOD_MS   5000U
#define PET_KEY_SCAN_MS        10U
#define KEY_DEBOUNCE_MS        20U

#define PET_TASK_STACK     0x1000
#define PET_SENSOR_PRIO    26
#define PET_KEY_PRIO       24
#define PET_REPORT_PRIO    25

#define PET_I2C_BUS       ((i2c_bus_t)PET_I2C_BUS_ID)
#define KEY_PIN          ((pin_t)PET_BUTTON_GPIO)

/* ===================== ② I2C 底层 ===================== */

static errcode_t i2c_bus_init(void)
{
    errcode_t ret;
    ret = uapi_pin_set_mode((pin_t)OLED_SCL_PIN, PET_I2C_PIN_MODE);
    osal_printk("[pet] pin SCL(%d) mode ret=0x%x\r\n", OLED_SCL_PIN, ret);
    ret = uapi_pin_set_mode((pin_t)OLED_SDA_PIN, PET_I2C_PIN_MODE);
    osal_printk("[pet] pin SDA(%d) mode ret=0x%x\r\n", OLED_SDA_PIN, ret);
    ret = uapi_i2c_master_init(PET_I2C_BUS, PET_I2C_BAUDRATE, 0);
    osal_printk("[pet] i2c_master_init bus=%d baud=%d ret=0x%x\r\n",
                PET_I2C_BUS_ID, PET_I2C_BAUDRATE, ret);
    return ret;
}

static errcode_t i2c_write(uint16_t addr, const uint8_t *buf, uint32_t len)
{
    i2c_data_t d = {0};
    errcode_t ret;
    d.send_buf = (uint8_t *)buf;
    d.send_len = len;
    ret = uapi_i2c_master_write(PET_I2C_BUS, addr, &d);
    if (ret != ERRCODE_SUCC) {
        osal_printk("[pet_i2c] W addr=0x%02X fail 0x%x\r\n", addr, ret);
    }
    return ret;
}

static errcode_t i2c_read(uint16_t addr, uint8_t *buf, uint32_t len)
{
    i2c_data_t d = {0};
    errcode_t ret;
    d.receive_buf = buf;
    d.receive_len = len;
    ret = uapi_i2c_master_read(PET_I2C_BUS, addr, &d);
    if (ret != ERRCODE_SUCC) {
        osal_printk("[pet_i2c] R addr=0x%02X fail 0x%x\r\n", addr, ret);
    }
    return ret;
}

/* 上电静默扫描 I2C 总线 0x08~0x77，串口打印所有应答设备地址，用于定位传感器是否在线 */
static void i2c_scan(void)
{
    uint8_t dummy[1] = {0};
    uint16_t addr;
    osal_printk("[pet] i2c scan start\r\n");
    for (addr = 0x08U; addr <= 0x77U; addr++) {
        i2c_data_t d = {0};
        errcode_t ret;
        d.receive_buf = dummy;
        d.receive_len = 1U;
        ret = uapi_i2c_master_read(PET_I2C_BUS, addr, &d);
        if (ret == ERRCODE_SUCC) {
            osal_printk("[pet] i2c found addr=0x%02X\r\n", addr);
        }
    }
    osal_printk("[pet] i2c scan done\r\n");
}

/* ===================== ③ 温湿度传感器 SHT30 / AHT20 ===================== */

#define SHT30_MEASURE_CMD    0x2C06
#define SHT30_CRC_POLY       0x31
#define SHT30_CRC_INIT       0xFF
#define AHT20_ADDR           PET_AHT20_I2C_ADDR
#define AHT20_CMD_SOFT_RST   0xBA
#define AHT20_CMD_INIT       0xBE
#define AHT20_CMD_MEASURE    0xAC
#define AHT20_CMD_STATUS    0x71
#define AHT20_BUSY_MASK      0x80U
#define AHT20_CALI_MASK      0x08U
#define AHT20_MAX_RETRY      10U

typedef struct {
    int32_t temperature_tenths;
    uint32_t humidity_tenths;
} pet_measurement_t;

typedef enum {
    SENSOR_NONE = 0,
    SENSOR_SHT30,
    SENSOR_AHT20
} sensor_type_t;

static volatile sensor_type_t g_sensor = SENSOR_NONE;

static uint8_t sht30_crc(const uint8_t *data, uint32_t len)
{
    uint8_t crc = SHT30_CRC_INIT;
    uint32_t i;
    uint32_t b;
    for (i = 0; i < len; i++) {
        crc ^= data[i];
        for (b = 0; b < 8U; b++) {
            if ((crc & 0x80U) != 0U) {
                crc = (uint8_t)((crc << 1) ^ SHT30_CRC_POLY);
            } else {
                crc = (uint8_t)(crc << 1);
            }
        }
    }
    return crc;
}

static errcode_t sht30_measure(pet_measurement_t *out)
{
    uint8_t cmd[2];
    uint8_t r[6] = {0};
    uint32_t rawt;
    uint32_t rawh;
    errcode_t ret;

    cmd[0] = (uint8_t)(SHT30_MEASURE_CMD >> 8);
    cmd[1] = (uint8_t)(SHT30_MEASURE_CMD & 0xFFU);
    ret = i2c_write(PET_SHT30_I2C_ADDR, cmd, 2U);
    if (ret != ERRCODE_SUCC) {
        return ret;
    }
    osal_msleep(20U);
    ret = i2c_read(PET_SHT30_I2C_ADDR, r, 6U);
    if (ret != ERRCODE_SUCC) {
        return ret;
    }
    if (sht30_crc(&r[0], 2U) != r[2]) {
        return ERRCODE_FAIL;
    }
    if (sht30_crc(&r[3], 2U) != r[5]) {
        return ERRCODE_FAIL;
    }
    rawt = ((uint32_t)r[0] << 8) | r[1];
    rawh = ((uint32_t)r[3] << 8) | r[4];
    out->temperature_tenths =
        (int32_t)(-450LL + (((int64_t)1750LL * (int64_t)rawt + 32767LL) / 65535LL));
    out->humidity_tenths =
        (uint32_t)(((uint64_t)1000UL * (uint64_t)rawh + 32767UL) / 65535UL);
    if (out->humidity_tenths > 1000UL) {
        out->humidity_tenths = 1000UL;
    }
    return ERRCODE_SUCC;
}

/* ===== AHT20：逐字移植官方 demo/environment/aht20.c 流程（float 解析） ===== */
#define AHT20_STARTUP_TIME_MS      200U   /* 软复位后等待 20*10=200ms */
#define AHT20_CALIBRATION_TIME_MS  400U   /* 校准命令后等待 40*10=400ms */
#define AHT20_RESOLUTION           (1UL << 20)

static errcode_t aht20_write(const uint8_t *buf, uint32_t len)
{
    return i2c_write(AHT20_ADDR, buf, len);
}

static errcode_t aht20_read(uint8_t *buf, uint32_t len)
{
    return i2c_read(AHT20_ADDR, buf, len);
}

/* 校准：发 0x71 读状态，忙(bit7)或未校准(bit3=0)则软复位 0xBA->等->发 0xBE/08/00->等 */
static errcode_t aht20_calibrate(void)
{
    uint8_t st[6] = {0};
    uint8_t status_cmd[1] = {AHT20_CMD_STATUS};
    uint8_t rst[1] = {AHT20_CMD_SOFT_RST};
    uint8_t ini[3] = {AHT20_CMD_INIT, 0x08, 0x00};
    errcode_t ret;

    ret = aht20_write(status_cmd, 1U);
    if (ret != ERRCODE_SUCC) {
        return ret;
    }
    ret = aht20_read(st, 6U);
    if (ret != ERRCODE_SUCC) {
        return ret;
    }
    if ((st[0] & AHT20_BUSY_MASK) != 0U || (st[0] & AHT20_CALI_MASK) == 0U) {
        ret = aht20_write(rst, 1U);
        if (ret != ERRCODE_SUCC) {
            return ret;
        }
        osal_msleep(AHT20_STARTUP_TIME_MS);
        ret = aht20_write(ini, 3U);
        if (ret != ERRCODE_SUCC) {
            return ret;
        }
        osal_msleep(AHT20_CALIBRATION_TIME_MS);
    }
    return ERRCODE_SUCC;
}

/* 发送触发测量命令 0xAC/0x33/0x00 */
static errcode_t aht20_start_measure(void)
{
    uint8_t cmd[3] = {AHT20_CMD_MEASURE, 0x33, 0x00};
    return aht20_write(cmd, 3U);
}

/* 读取结果：直接读 6 字节，忙位 bit7=1 则循环等 10ms 重读，再按官方公式换算 */
static errcode_t aht20_get_result(pet_measurement_t *out)
{
    uint8_t buf[6] = {0};
    uint32_t i = 0U;
    uint32_t humi_raw;
    uint32_t temp_raw;
    float humi;
    float temp;
    errcode_t ret;

    ret = aht20_read(buf, 6U);
    if (ret != ERRCODE_SUCC) {
        return ret;
    }
    for (i = 0U; (buf[0] & AHT20_BUSY_MASK) != 0U && i < AHT20_MAX_RETRY; i++) {
        osal_msleep(10U);
        ret = aht20_read(buf, 6U);
        if (ret != ERRCODE_SUCC) {
            return ret;
        }
    }
    if (i >= AHT20_MAX_RETRY) {
        osal_printk("[pet] AHT20 busy timeout\r\n");
        return ERRCODE_FAIL;
    }

    humi_raw = ((uint32_t)buf[1] << 12) | ((uint32_t)buf[2] << 4) | ((uint32_t)buf[3] >> 4);
    temp_raw = (((uint32_t)buf[3] & 0x0FU) << 16) | ((uint32_t)buf[4] << 8) | buf[5];
    humi = (float)humi_raw / (float)AHT20_RESOLUTION * 100.0f;
    temp = (float)temp_raw / (float)AHT20_RESOLUTION * 200.0f - 50.0f;
    out->humidity_tenths = (uint32_t)(humi * 10.0f + 0.5f);
    out->temperature_tenths = (int32_t)(temp * 10.0f + (temp >= 0.0f ? 0.5f : -0.5f));
    if (out->humidity_tenths > 1000UL) {
        out->humidity_tenths = 1000UL;
    }
    return ERRCODE_SUCC;
}

static errcode_t sensor_detect(void)
{
    pet_measurement_t m;
    uint32_t k;
    /* 对齐官方 aht20_test.c：只以 calibrate 成功识别 AHT20（while calibrate!=0 重试），
     * 不在识别阶段强求首轮测量成功；测量由主循环每轮 start_measure->get_result 完成。 */
    for (k = 0U; k < 30U; k++) {
        if (aht20_calibrate() == ERRCODE_SUCC) {
            g_sensor = SENSOR_AHT20;
            osal_printk("[pet] sensor = AHT20 (calibrate ok)\r\n");
            return ERRCODE_SUCC;
        }
        osal_msleep(100U);
    }
    if (sht30_measure(&m) == ERRCODE_SUCC) {
        g_sensor = SENSOR_SHT30;
        osal_printk("[pet] sensor = SHT30\r\n");
        return ERRCODE_SUCC;
    }
    g_sensor = SENSOR_NONE;
    return ERRCODE_FAIL;
}

static errcode_t sensor_read(pet_measurement_t *out)
{
    errcode_t ret;
    if (g_sensor == SENSOR_SHT30) {
        return sht30_measure(out);
    }
    if (g_sensor == SENSOR_AHT20) {
        ret = aht20_start_measure();
        if (ret != ERRCODE_SUCC) {
            return ret;
        }
        return aht20_get_result(out);
    }
    return ERRCODE_FAIL;
}

/* ===================== ④ 数据快照（供上报任务读取） ===================== */

static volatile uint32_t g_seq = 0UL;
static volatile int32_t g_temp = 0L;
static volatile uint32_t g_hum = 0UL;
static volatile uint8_t g_valid = 0U;

static void snapshot_publish(int32_t t, uint32_t h)
{
    uint32_t s;
    do {
        s = g_seq;
    } while ((s & 1UL) != 0UL);
    g_seq = s + 1UL;
    __sync_synchronize();
    g_temp = t;
    g_hum = h;
    g_valid = 1U;
    __sync_synchronize();
    g_seq = s + 2UL;
}

static bool snapshot_read(pet_measurement_t *out)
{
    uint32_t s1;
    uint32_t s2;
    if (out == NULL) {
        return false;
    }
    for (;;) {
        s1 = g_seq;
        if ((s1 & 1UL) == 0UL) {
            out->temperature_tenths = g_temp;
            out->humidity_tenths = g_hum;
            __sync_synchronize();
            s2 = g_seq;
            if (s1 == s2) {
                break;
            }
        }
    }
    return g_valid != 0U;
}

static void fmt_tenths(int32_t v, char *out, size_t cap)
{
    uint32_t a;
    if (v < 0) {
        a = (uint32_t)(-v);
        (void)snprintf(out, cap, "-%u.%u", a / 10U, a % 10U);
    } else {
        a = (uint32_t)v;
        (void)snprintf(out, cap, "%u.%u", a / 10U, a % 10U);
    }
}

/* ===================== ⑤ SK6812 板载三色灯 ===================== */

typedef enum {
    COLOR_OFF = 0,
    COLOR_RED,
    COLOR_GREEN,
    COLOR_BLUE,
    COLOR_MAX
} pet_color_t;

static volatile pet_color_t g_color = COLOR_RED;
static volatile bool g_buzzer_on = false;

static void sk_one_num(void)
{
    uapi_reg_setbit(SK_REG_HIGH, SK_LED_PIN);
    uapi_tcxo_delay_count(8);
    uapi_reg_setbit(SK_REG_LOW, SK_LED_PIN);
    uapi_tcxo_delay_us(2);
}

static void sk_zero_num(void)
{
    uint32_t preg = 0;
    uapi_reg_setbit(SK_REG_HIGH, SK_LED_PIN);
    for (int i = 0; i < 7; i++) {
        uapi_reg_read32(SK_REG_HIGH, preg);
    }
    (void)preg;
    uapi_reg_setbit(SK_REG_LOW, SK_LED_PIN);
    uapi_tcxo_delay_us(2);
}

static void sk_send_byte(uint8_t dat)
{
    for (int i = 7; i >= 0; i--) {
        if ((dat & (1 << i)) != 0) {
            sk_one_num();
        } else {
            sk_zero_num();
        }
    }
}

/* 照搬官方 tricolored_sample.c：裸时序，不加关中断，避免干扰 one/zero 精确脉宽 */
static void sk_refresh(uint8_t g, uint8_t r, uint8_t b)
{
    sk_send_byte(g);
    sk_send_byte(r);
    sk_send_byte(b);
    uapi_reg_setbit(SK_REG_LOW, SK_LED_PIN);
    uapi_tcxo_delay_us(90);
}

static const char *color_name(pet_color_t c)
{
    switch (c) {
        case COLOR_RED:
            return "RED";
        case COLOR_GREEN:
            return "GREEN";
        case COLOR_BLUE:
            return "BLUE";
        default:
            return "OFF";
    }
}

static void rgb_apply(pet_color_t c)
{
    switch (c) {
        case COLOR_RED:
            sk_refresh(0, 255, 0);
            break;
        case COLOR_GREEN:
            sk_refresh(255, 0, 0);
            break;
        case COLOR_BLUE:
            sk_refresh(0, 0, 255);
            break;
        default:
            sk_refresh(0, 0, 0);
            break;
    }
    osal_printk("[pet_rgb] %s applied\r\n", color_name(c));
}

/* 按一下切一档，切完保持（红->绿->蓝->灭->红...） */
static void rgb_next_color(void)
{
    pet_color_t n = (pet_color_t)((uint32_t)g_color + 1U);
    if (n >= COLOR_MAX) {
        n = COLOR_OFF;
    }
    g_color = n;
    rgb_apply(n);
    osal_printk("[pet_key] color -> %s\r\n", color_name(n));
}

/* ===================== ⑥ 蜂鸣器（PWM 组1通道1，循环） ===================== */

static void buzzer_set(bool on)
{
    if (g_buzzer_on == on) {
        return;
    }
    g_buzzer_on = on;
    if (on) {
        uint8_t ch = BUZZER_PWM_CHANNEL;
        uapi_pwm_set_group(BUZZER_PWM_GROUP, &ch, 1);
        uapi_pwm_start_group(BUZZER_PWM_GROUP);
    } else {
        uapi_pwm_stop_group(BUZZER_PWM_GROUP);
    }
    osal_printk("[pet_buzzer] %s\r\n", on ? "ON (alarm)" : "OFF");
}

/* ===================== ⑦ OLED 显示（项目自带 ssd1306 库） ===================== */

/* 屏上固定四行：温度 / 湿度 / 灯状态 / 报警状态
 * 行高 16px（y=0/16/32/48），Fill 清屏一次，四行画完统一刷新。
 * 所有标签控制在一行宽度内，避免溢出续写串行。 */
static void oled_render(const pet_measurement_t *m, bool have_data)
{
    char line[20];
    uint32_t h = m->humidity_tenths;

    ssd1306_Fill(Black);

    /* 第 1 行：温度 */
    ssd1306_SetCursor(0, 0);
    if (have_data) {
        (void)snprintf(line, sizeof(line), "T:%d.%dC",
                       m->temperature_tenths / 10, m->temperature_tenths % 10);
    } else {
        (void)snprintf(line, sizeof(line), "T:--.-C");
    }
    ssd1306_DrawString(line, Font_7x10, White);

    /* 第 2 行：湿度 */
    ssd1306_SetCursor(0, 16);
    if (have_data) {
        (void)snprintf(line, sizeof(line), "H:%u.%u%%", h / 10, h % 10);
    } else {
        (void)snprintf(line, sizeof(line), "H:--.-%%");
    }
    ssd1306_DrawString(line, Font_7x10, White);

    /* 第 3 行：灯颜色（短标签，避免超行） */
    ssd1306_SetCursor(0, 32);
    (void)snprintf(line, sizeof(line), "LED:%s", color_name(g_color));
    ssd1306_DrawString(line, Font_7x10, White);

    /* 第 4 行：报警 / 正常 */
    ssd1306_SetCursor(0, 48);
    ssd1306_DrawString(g_buzzer_on ? "ALARM!" : "PET-HOUSE OK",
                       Font_7x10, White);

    ssd1306_UpdateScreen();
}

/* 按键切色后立即重画一屏，让 LED 颜色文字马上跟上灯，不必等下一个采样周期 */
static void oled_refresh_now(void)
{
    pet_measurement_t m;
    bool have = snapshot_read(&m);
    oled_render(&m, have);
}

/* ===================== ⑧ 采样 + 显示任务 ===================== */

static void *sensor_task(const char *arg)
{
    pet_measurement_t data;
    pet_measurement_t last = {0, 0};
    errcode_t ret;
    uint32_t cnt = 0U;
    bool have_data = false;
    (void)arg;

    /* 屏已在 pet_system_entry 上电初始化，这里只负责刷新数据 */

    for (uint32_t i = 0; i < 10U; i++) {
        if (sensor_detect() == ERRCODE_SUCC) {
            break;
        }
        osal_msleep(200U);
    }

    for (;;) {
        if (g_sensor == SENSOR_NONE) {
            (void)sensor_detect();
        }
        ret = sensor_read(&data);
        if (ret == ERRCODE_SUCC) {
            bool hot;
            bool wet;
            cnt++;
            last = data;
            have_data = true;
            snapshot_publish(data.temperature_tenths, data.humidity_tenths);
            {
                char ts[16];
                char hs[16];
                fmt_tenths(data.temperature_tenths, ts, sizeof(ts));
                fmt_tenths((int32_t)data.humidity_tenths, hs, sizeof(hs));
                osal_printk("[pet_sensor] #%u T=%s H=%s\r\n", cnt, ts, hs);
            }
            hot = data.temperature_tenths >= TEMP_ALARM_TENTHS;
            wet = data.humidity_tenths >= HUM_ALARM_TENTHS;
            if (hot || wet) {
                buzzer_set(true);
            } else if (data.temperature_tenths <= TEMP_CLEAR_TENTHS &&
                       data.humidity_tenths <= HUM_CLEAR_TENTHS) {
                buzzer_set(false);
            }
            oled_render(&data, true);
        } else {
            osal_printk("[pet_sensor] fail 0x%x\r\n", ret);
            /* 读不到也把屏刷成占位，避免一直停在开机字 */
            oled_render(&last, have_data);
        }
        osal_msleep(PET_SAMPLE_PERIOD_MS);
    }
    return NULL;
}

/* ===================== ⑨ 按键任务（下降沿：按一下切一档，保持） ===================== */

static void *key_task(const char *arg)
{
    bool was_pressed = false;
    (void)arg;

    for (;;) {
        bool now = (uapi_gpio_get_val(KEY_PIN) == GPIO_LEVEL_LOW);
        if (now && !was_pressed) {
            osal_msleep(KEY_DEBOUNCE_MS);
            if (uapi_gpio_get_val(KEY_PIN) == GPIO_LEVEL_LOW) {
                rgb_next_color();
                oled_refresh_now();
                while (uapi_gpio_get_val(KEY_PIN) == GPIO_LEVEL_LOW) {
                    osal_msleep(5U);
                }
            }
        }
        was_pressed = now;
        osal_msleep(PET_KEY_SCAN_MS);
    }
    return NULL;
}

/* ===================== ⑩ 5s 上报华为云 IoTDA（占位） ===================== */

#ifndef IOTDA_DEVICE_ID
#define IOTDA_DEVICE_ID "填你的设备id"
#endif
#define IOTDA_SERVICE_ID   "Terminal"
#define IOTDA_REPORT_TOPIC "$oc/devices/" IOTDA_DEVICE_ID "/sys/properties/report"

static bool cloud_connected = false;

__attribute__((weak)) void mqtt_publish(const char *topic, const char *payload)
{
    (void)topic;
    osal_printk("[pet_report] %s\r\n", payload);
}

__attribute__((weak)) void iotda_mqtt_init(void)
{
    osal_printk("[pet_report] mqtt init\r\n");
}

__attribute__((weak)) void iotda_connect(void)
{
    if (cloud_connected) {
        return;
    }
    cloud_connected = true;
    osal_printk("[pet_report] connected\r\n");
}

static void *report_task(const char *arg)
{
    char buf[256];
    char ts[16];
    char hs[16];
    pet_measurement_t m;
    (void)arg;

    iotda_mqtt_init();
    iotda_connect();

    for (;;) {
        if (cloud_connected && snapshot_read(&m)) {
            fmt_tenths(m.temperature_tenths, ts, sizeof(ts));
            fmt_tenths((int32_t)m.humidity_tenths, hs, sizeof(hs));
            (void)snprintf(buf, sizeof(buf),
                "{\"services\":[{\"service_id\":\"%s\",\"properties\":{\"temp\":%s,\"hum\":%s}}]}",
                IOTDA_SERVICE_ID, ts, hs);
            mqtt_publish(IOTDA_REPORT_TOPIC, buf);
            osal_printk("[pet_report] temp=%s hum=%s\r\n", ts, hs);
        }
        osal_msleep(PET_REPORT_PERIOD_MS);
    }
    return NULL;
}

/* ===================== ⑪ 初始化 + 入口 ===================== */

static void pet_create_task(osal_kthread_handler h, const char *name, uint8_t prio)
{
    osal_task *t = osal_kthread_create(h, 0, name, PET_TASK_STACK);
    if (t != NULL) {
        osal_kthread_set_priority(t, prio);
        osal_kfree(t);
    } else {
        osal_printk("[pet] create %s fail\r\n", name);
    }
}

static void pet_system_entry(void)
{
    pwm_config_t buzzer_cfg = {20000, 10000, 0, 0xFF, true};
    pet_measurement_t blank = {0, 0};

    /* 上电立刻初始化 OLED（照官方 helloworld_oled，不依赖任务、不被传感器门控） */
    {
        errcode_t i2c_ret = i2c_bus_init();
        osal_printk("[pet] i2c_bus_init ret=0x%x\r\n", i2c_ret);
        i2c_scan();
        ssd1306_Init();
        oled_render(&blank, false);
        osal_printk("[pet] OLED ready\r\n");
    }

    /* SK6812 初始化 */
    uapi_pin_set_mode(SK_LED_PIN, SK_LED_MODE);
    uapi_gpio_set_dir(SK_LED_PIN, GPIO_DIRECTION_OUTPUT);
    uapi_reg_setbit(SK_REG_LOW, SK_LED_PIN);
    uapi_tcxo_delay_us(100);

    /* 蜂鸣器 PWM 初始化 */
    uapi_pin_set_mode(PET_BUZZER_PIN, BUZZER_PIN_MODE);
    uapi_pwm_init();
    uapi_pwm_open(BUZZER_PWM_CHANNEL, &buzzer_cfg);

    /* 按键 */
    uapi_pin_set_mode(KEY_PIN, PET_GPIO_PIN_MODE);
    uapi_gpio_set_dir(KEY_PIN, GPIO_DIRECTION_INPUT);

    rgb_apply(g_color);
    osal_printk("[pet] SK6812=GPIO5 BUZ=GPIO09(PWM ch1) KEY=%d\r\n",
                PET_BUTTON_GPIO);

    osal_kthread_lock();
    pet_create_task((osal_kthread_handler)sensor_task, "PetSensorTask", PET_SENSOR_PRIO);
    pet_create_task((osal_kthread_handler)key_task, "PetKeyTask", PET_KEY_PRIO);
    pet_create_task((osal_kthread_handler)report_task, "PetReportTask", PET_REPORT_PRIO);
    osal_kthread_unlock();
}

app_run(pet_system_entry);

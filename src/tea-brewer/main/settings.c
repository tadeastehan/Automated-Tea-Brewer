/*
 * SPDX-FileCopyrightText: 2023 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: CC0-1.0
 */

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_check.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "bsp/esp-bsp.h"
#include "settings.h"

static const char *TAG = "settings";

#define NAME_SPACE      "sys_param"
#define KEY             "param"
#define TEA_NAME_KEY    "tea_names"
#define TEA_NAME_MAX    20
#define MAGIC_HEAD      0xAA

static const char *k_default_tea_names[MAX_TEA_TYPES] = {
    "Green Tea",
    "Black Tea",
    "Herbal Tea",
    "Fruit Tea",
    "White Tea",
    "Functional Tea"
};

static char g_tea_names[MAX_TEA_TYPES][TEA_NAME_MAX + 1] = {
    "Green Tea",
    "Black Tea",
    "Herbal Tea",
    "Fruit Tea",
    "White Tea",
    "Functional Tea"
};
static bool g_tea_names_loaded = false;

static void settings_load_tea_names(void)
{
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(NAME_SPACE, NVS_READONLY, &handle);
    if (err == ESP_OK) {
        char stored[MAX_TEA_TYPES][TEA_NAME_MAX + 1];
        size_t len = sizeof(stored);
        err = nvs_get_blob(handle, TEA_NAME_KEY, stored, &len);
        nvs_close(handle);
        if (err == ESP_OK && len == sizeof(stored)) {
            memcpy(g_tea_names, stored, sizeof(stored));
        }
    }

    for (int i = 0; i < MAX_TEA_TYPES; i++) {
        g_tea_names[i][TEA_NAME_MAX] = '\0';
        if (g_tea_names[i][0] == '\0') {
            strncpy(g_tea_names[i], k_default_tea_names[i], TEA_NAME_MAX);
            g_tea_names[i][TEA_NAME_MAX] = '\0';
        }
    }
    g_tea_names_loaded = true;
}

static void settings_store_tea_names(void)
{
    nvs_handle_t handle = 0;
    if (nvs_open(NAME_SPACE, NVS_READWRITE, &handle) != ESP_OK) {
        return;
    }
    nvs_set_blob(handle, TEA_NAME_KEY, g_tea_names, sizeof(g_tea_names));
    nvs_commit(handle);
    nvs_close(handle);
}

static sys_param_t g_sys_param = {0};

static const sys_param_t g_default_sys_param = {
    .magic = MAGIC_HEAD,
    .need_hint = 1,
    .language = LANGUAGE_EN,
    .idle_position = 0,      // Default idle position 0%
    .tea_params = {
        {.temperature = 80, .infusion_time = 120},   // Tea 0: Green Tea - 2 min, 80°C
        {.temperature = 100, .infusion_time = 240},  // Tea 1: Black Tea - 4 min, 100°C
        {.temperature = 100, .infusion_time = 360},  // Tea 2: Herbal Tea - 6 min, 100°C
        {.temperature = 100, .infusion_time = 360},  // Tea 3: Fruit Tea - 6 min, 100°C
        {.temperature = 80, .infusion_time = 240},   // Tea 4: White Tea - 4 min, 80°C
        {.temperature = 100, .infusion_time = 300},  // Tea 5: Functional Tea - 5 min, 100°C
    },
    .schedule_active = false,
    .schedule_hour = 0,
    .schedule_minute = 0,
    .schedule_target_temp = 0,
    .schedule_tea_index = 0,
};

static esp_err_t settings_check(sys_param_t *param)
{
    esp_err_t ret;
    ESP_GOTO_ON_FALSE(param->magic == MAGIC_HEAD, ESP_ERR_INVALID_ARG, reset, TAG, "magic incorrect");
    ESP_GOTO_ON_FALSE(param->language < LANGUAGE_MAX, ESP_ERR_INVALID_ARG, reset, TAG, "language incorrect");
    return ret;
reset:
    ESP_LOGW(TAG, "Set to default");
    memcpy(&g_sys_param, &g_default_sys_param, sizeof(sys_param_t));
    return ret;
}

esp_err_t settings_read_parameter_from_nvs(void)
{
    nvs_handle_t my_handle = 0;
    esp_err_t ret = nvs_open(NAME_SPACE, NVS_READONLY, &my_handle);
    if (ESP_ERR_NVS_NOT_FOUND == ret) {
        ESP_LOGW(TAG, "Not found, Set to default");
        memcpy(&g_sys_param, &g_default_sys_param, sizeof(sys_param_t));
        settings_write_parameter_to_nvs();
        settings_load_tea_names();
        return ESP_OK;
    }

    ESP_GOTO_ON_FALSE(ESP_OK == ret, ret, err, TAG, "nvs open failed (0x%x)", ret);

    size_t len = sizeof(sys_param_t);
    ret = nvs_get_blob(my_handle, KEY, &g_sys_param, &len);
    ESP_GOTO_ON_FALSE(ESP_OK == ret, ret, err, TAG, "can't read param");
    nvs_close(my_handle);

    settings_check(&g_sys_param);
    settings_load_tea_names();
    return ret;
err:
    if (my_handle) {
        nvs_close(my_handle);
    }
    settings_load_tea_names();
    return ret;
}

esp_err_t settings_write_parameter_to_nvs(void)
{
    ESP_LOGI(TAG, "Saving settings");
    settings_check(&g_sys_param);
    nvs_handle_t my_handle = {0};
    esp_err_t err = nvs_open(NAME_SPACE, NVS_READWRITE, &my_handle);
    if (err != ESP_OK) {
        ESP_LOGI(TAG, "Error (%s) opening NVS handle!\n", esp_err_to_name(err));
    } else {
        err = nvs_set_blob(my_handle, KEY, &g_sys_param, sizeof(sys_param_t));
        err |= nvs_commit(my_handle);
        nvs_close(my_handle);
    }
    return ESP_OK == err ? ESP_OK : ESP_FAIL;
}

sys_param_t *settings_get_parameter(void)
{
    return &g_sys_param;
}

void settings_set_idle_position(int position)
{
    g_sys_param.idle_position = position;
    settings_write_parameter_to_nvs();
}

int settings_get_idle_position(void)
{
    return g_sys_param.idle_position;
}

void settings_set_idle_position_no_save(int position)
{
    g_sys_param.idle_position = position;
}

void settings_flush_idle_position(void)
{
    settings_write_parameter_to_nvs();
}

void settings_set_tea_temperature(uint8_t tea_index, uint8_t temperature)
{
    if (tea_index < MAX_TEA_TYPES && temperature >= 75 && temperature <= 100) {
        g_sys_param.tea_params[tea_index].temperature = temperature;
        settings_write_parameter_to_nvs();
    }
}

uint8_t settings_get_tea_temperature(uint8_t tea_index)
{
    if (tea_index < MAX_TEA_TYPES) {
        return g_sys_param.tea_params[tea_index].temperature;
    }
    return 100;  // Default fallback
}

void settings_set_tea_infusion_time(uint8_t tea_index, uint16_t seconds)
{
    if (tea_index < MAX_TEA_TYPES && seconds < 900) {  // Max 14:59
        g_sys_param.tea_params[tea_index].infusion_time = seconds;
        settings_write_parameter_to_nvs();
    }
}

uint16_t settings_get_tea_infusion_time(uint8_t tea_index)
{
    if (tea_index < MAX_TEA_TYPES) {
        return g_sys_param.tea_params[tea_index].infusion_time;
    }
    return 180;  // Default 3 minutes
}

void settings_set_tea_temperature_no_save(uint8_t tea_index, uint8_t temperature)
{
    if (tea_index < MAX_TEA_TYPES && temperature >= 75 && temperature <= 100) {
        g_sys_param.tea_params[tea_index].temperature = temperature;
    }
}

void settings_set_tea_infusion_time_no_save(uint8_t tea_index, uint16_t seconds)
{
    if (tea_index < MAX_TEA_TYPES && seconds < 900) {  // Max 14:59
        g_sys_param.tea_params[tea_index].infusion_time = seconds;
    }
}

void settings_flush_tea_params(void)
{
    settings_write_parameter_to_nvs();
}

const char *settings_get_tea_name(uint8_t tea_index)
{
    if (!g_tea_names_loaded) {
        settings_load_tea_names();
    }
    if (tea_index >= MAX_TEA_TYPES) {
        return "";
    }
    return g_tea_names[tea_index];
}

void settings_set_tea_name(uint8_t tea_index, const char *name)
{
    if (tea_index >= MAX_TEA_TYPES || name == NULL) {
        return;
    }

    char cleaned[TEA_NAME_MAX + 1];
    size_t n = 0;
    size_t lead = 0;
    while (name[n] != '\0' && n < TEA_NAME_MAX) {
        unsigned char c = (unsigned char)name[n];
        if (c < 0x20) {
            break;
        }
        if ((c & 0xC0) != 0x80) {
            lead = n;
        }
        n++;
    }
    if (n == TEA_NAME_MAX && name[n] != '\0' && ((unsigned char)name[n] & 0xC0) == 0x80) {
        n = lead;
    }
    while (n > 0 && name[n - 1] == ' ') {
        n--;
    }
    size_t start = 0;
    while (start < n && name[start] == ' ') {
        start++;
    }
    if (start >= n) {
        return;
    }

    memset(cleaned, 0, sizeof(cleaned));
    memcpy(cleaned, name + start, n - start);
    if (strncmp(g_tea_names[tea_index], cleaned, TEA_NAME_MAX) == 0) {
        return;
    }
    memcpy(g_tea_names[tea_index], cleaned, sizeof(cleaned));
    settings_store_tea_names();
}

void settings_set_schedule(uint8_t hour, uint8_t minute, uint8_t target_temp, uint8_t tea_index)
{
    g_sys_param.schedule_active = true;
    g_sys_param.schedule_hour = hour;
    g_sys_param.schedule_minute = minute;
    g_sys_param.schedule_target_temp = target_temp;
    g_sys_param.schedule_tea_index = tea_index;
    settings_write_parameter_to_nvs();
}

void settings_clear_schedule(void)
{
    g_sys_param.schedule_active = false;
    settings_write_parameter_to_nvs();
}

bool settings_get_schedule(uint8_t *hour, uint8_t *minute, uint8_t *target_temp, uint8_t *tea_index)
{
    if (!g_sys_param.schedule_active) {
        return false;
    }
    
    if (hour) *hour = g_sys_param.schedule_hour;
    if (minute) *minute = g_sys_param.schedule_minute;
    if (target_temp) *target_temp = g_sys_param.schedule_target_temp;
    if (tea_index) *tea_index = g_sys_param.schedule_tea_index;
    
    return true;
}

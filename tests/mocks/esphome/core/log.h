#pragma once
#include <cstdio>
#define ESP_LOGD(tag, fmt, ...) ((void)sizeof(printf(fmt, ##__VA_ARGS__)), (void)(tag))
#define ESP_LOGI(tag, fmt, ...) ((void)sizeof(printf(fmt, ##__VA_ARGS__)), (void)(tag))
#define ESP_LOGW(tag, fmt, ...) ((void)sizeof(printf(fmt, ##__VA_ARGS__)), (void)(tag))
#define ESP_LOGE(tag, fmt, ...) ((void)sizeof(printf(fmt, ##__VA_ARGS__)), (void)(tag))
#define ESP_LOGCONFIG(tag, fmt, ...) ((void)sizeof(printf(fmt, ##__VA_ARGS__)), (void)(tag))

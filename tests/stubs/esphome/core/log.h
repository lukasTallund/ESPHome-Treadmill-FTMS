#pragma once

template<typename... Args> inline void test_log(const char *, const char *, Args...) {}
#define ESP_LOGI(...) test_log(__VA_ARGS__)
#define ESP_LOGCONFIG(...) test_log(__VA_ARGS__)

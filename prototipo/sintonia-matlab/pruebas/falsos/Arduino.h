// Sustituto mínimo de Arduino/FreeRTOS para ejecutar el firmware en la PC (solo pruebas).
#pragma once

#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <deque>
#include <string>
#include <vector>

#define OUTPUT 1
#define HIGH 1
#define LOW 0

inline uint32_t g_millis = 0;
inline uint32_t millis() { return g_millis; }
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}

struct SerialFalso {
    std::deque<char> entrada;
    std::string salida;
    void begin(unsigned long) {}
    void setRxBufferSize(int) {}
    void setTxBufferSize(int) {}
    int available() { return static_cast<int>(entrada.size()); }
    int read() {
        const char c = entrada.front();
        entrada.pop_front();
        return c;
    }
    void println(const char* s = "") { salida += s; salida += "\n"; }
    void printf(const char* formato, ...) {
        char b[256];
        va_list a;
        va_start(a, formato);
        vsnprintf(b, sizeof(b), formato, a);
        va_end(a);
        salida += b;
    }
};
inline SerialFalso Serial;

// ---- FreeRTOS ----
struct Cola {
    size_t capacidad, tam;
    std::deque<std::vector<unsigned char>> datos;
};
using QueueHandle_t = Cola*;
using TickType_t = uint32_t;
constexpr int pdTRUE = 1;
constexpr int pdFALSE = 0;
#define pdMS_TO_TICKS(ms) (ms)
inline QueueHandle_t xQueueCreate(size_t n, size_t tam) { return new Cola{n, tam, {}}; }
inline int xQueueSend(QueueHandle_t q, const void* p, int) {
    if (q->datos.size() >= q->capacidad) return pdFALSE;
    const unsigned char* b = static_cast<const unsigned char*>(p);
    q->datos.emplace_back(b, b + q->tam);
    return pdTRUE;
}
inline int xQueueReceive(QueueHandle_t q, void* p, int) {
    if (q->datos.empty()) return pdFALSE;
    memcpy(p, q->datos.front().data(), q->tam);
    q->datos.pop_front();
    return pdTRUE;
}
inline TickType_t xTaskGetTickCount() { return g_millis; }
int xTaskDelayUntil(TickType_t* previo, TickType_t periodo);   // lo define la prueba
inline void vTaskDelay(int) {}
inline void (*g_tarea)(void*) = nullptr;
inline void xTaskCreatePinnedToCore(void (*f)(void*), const char*, int, void*, int, void*, int) { g_tarea = f; }

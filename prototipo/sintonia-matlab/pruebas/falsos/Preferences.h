// Sustituto de la memoria no volátil del ESP32 (solo pruebas).
#pragma once

#include <map>
#include <string>

inline std::map<std::string, bool> g_memoria;

struct Preferences {
    bool begin(const char*, bool) { return true; }
    void end() {}
    bool getBool(const char* k, bool d) { return g_memoria.count(k) ? g_memoria[k] : d; }
    void putBool(const char* k, bool v) { g_memoria[k] = v; }
};

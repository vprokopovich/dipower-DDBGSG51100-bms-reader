# CLAUDE.md

ESP32-прошивка (Arduino + PlatformIO), которая опрашивает BMS PACE батареи Dipower DDBGSG51100
(LiFePO4 16S, 100 А·ч) по RS485 и отдаёт телеметрию: веб-страница `/`, JSON `/api/telemetry`,
журнал `/log`, `POST /api/rescan`, MQTT (`<base>/telemetry`, `<base>/status`).
Пользовательская документация — README.md и INSTRUCTIONS.md (на русском); общаться и писать
комментарии/логи тоже на русском.

Статус: связь с реальной BMS проверена — Modbus RTU, адрес 1, 9600 бод (по умолчанию
`BMS_PROTOCOL 1`, автопоиск — `BMS_PROTOCOL 0`). Строки версии BMS в регистрах 150–179
(`DD033-16S120JC11V123`). Открытая проблема: при зарядке инвертора от сети линия RS485 забита
помехами (нет заземления в квартире); с GND батареи (зелёная жила кабеля) и питанием от
павербанка не лечится. `tools/bms_probe.py` — опрос BMS с ПК через USB–RS485.
Всё о батарее №1 (старой; есть ещё вторая, не исследована) — `docs/battery-old.md`.
Инвертор Anern SCI EVO 6200: его порт RS485 исследуем сниффером `tools/rs485_sniff.py`
(на сервере 192.168.1.7); пока на контактах 1/2 тишина — журнал и план в `docs/inverter-experiments.md`.

## Команды

```bash
# Тесты разбора протоколов на ПК (без железа)
c++ -std=c++17 -I lib/PaceBms test/host/test_protocol.cpp lib/PaceBms/pace_protocol.cpp -o /tmp/test_protocol && /tmp/test_protocol

pio run -e esp32dev            # сборка: ESP32 DevKit + внешний модуль RS485
pio run -e tcan485             # сборка: LilyGO T-CAN485 (-DBOARD_TCAN485)
pio run -e <env> -t upload     # прошивка по USB
pio device monitor             # лог, 115200
```

PlatformIO на машине пользователя может быть не установлен (`pip install platformio`).

## Устройство кода

- `lib/PaceBms/` — чистый C++ без Arduino: сборка запросов и разбор ответов двух протоколов PACE
  (Modbus RTU fn 0x03, регистры 0–36; ASCII v2.5 `~25…\r`, CID2 0x42 аналоговые, 0x44 тревоги).
  Всё, что можно, держать здесь и покрывать тестами в `test/host/`.
- `src/main.cpp` — одним файлом: кольцевой лог, шина RS485 (UART2, ручной DE или автонаправление),
  автопоиск BMS (перебор скорость × адрес 0..15 × протокол, по одной пробе за `loop()`), опрос,
  ручная сборка JSON в статический буфер, WebServer, Wi-Fi с fallback-AP через 30 с, MQTT, OTA.
- `src/web_page.h` — HTML страницы в PROGMEM.
- `include/config.h` — все настройки через `#ifndef`, переопределяются в `include/secrets.h`
  (в .gitignore; шаблон — `secrets.example.h`). Там же номера выводов для каждой платы.
- `firmware/*.bin` — готовые merged-образы (прошиваются с 0x0), без Wi-Fi-настроек.
  После изменений кода их нужно пересобирать, иначе они устаревают.

## Железо пользователя

38-pin ESP32 DevKitC-клон: модуль ESP-32D (≈ WROOM-32D, 4 МБ flash, без PSRAM), micro-USB,
мост USB-UART в QFN-корпусе (вероятно CP2102), кнопки EN/BOOT. Прошивка — env `esp32dev`,
выводы по умолчанию (TX 17, RX 16, DE 4) на плате есть; питание модуля RS485 — с вывода «5V».
RS485 — стандартный синий модуль MAX485 (MAX485ESA, 5 В; R1–R4 10 кОм подтяжки к VCC,
R5/R6 20 кОм смещение A/B, R7 120 Ом терминатор), т.е. ровно «Вариант A»: VCC от 5 В,
RO через делитель 1к/2к.

## Важные детали

- RS485 BMS: 9600 8N1, адрес по DIP (одиночная = 1). RJ45: пин 1 = B, пин 2 = A, 4/5 = CAN.
- Знак тока: «+» заряд, «−» разряд. Неизвестные поля — NAN/-1 → `null` в JSON.
- Строки в JSON не экранируются — в warnings/protections не класть кавычки.
- Одна шина RS485 = один master; инвертор на той же шине помешает опросу.

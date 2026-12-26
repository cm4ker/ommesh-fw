# Как Heltec V4 делит радио между Wi-Fi и BLE

ESP32-S3 использует общий радиотракт 2,4 ГГц. Для устойчивой работы важно, кто и на какое время может его занять. Например, смена канала Wi-Fi тоже занимает радио, даже если на новом канале ещё нет пакетов для отправки.

## Что делает meshcore-rs

В [meshcore-rs 2d79a81](https://github.com/cm4ker/meshcore-rs/blob/2d79a81da68c9eb8d3942514e62d400af358b275/firmware/common/Cargo.toml#L10-L12) включена функция `coex`. Для сравнения взяты версии из [Cargo.lock](https://github.com/cm4ker/meshcore-rs/blob/2d79a81da68c9eb8d3942514e62d400af358b275/firmware/common/Cargo.lock) — `esp-radio 1.0.0-beta.1` и `esp-wifi-sys-esp32s3 0.3.0`. У [Companion](https://github.com/cm4ker/meshcore-rs/blob/2d79a81da68c9eb8d3942514e62d400af358b275/firmware/common/src/companion_app.rs#L123-L149) на S3 отключено энергосбережение Wi-Fi. В ommesh-fw блокировка перехода в сон при работающем BLE уже есть в `src/net/wifi_runtime.c`.

| Механизм | Что видно в реализации RS и Espressif | Что использует ommesh-fw |
|---|---|---|
| Время доступа к радио | [Адаптер Wi-Fi](https://github.com/esp-rs/esp-hal/blob/f769fcd27056b0837febe4209f3bae78ed764561/esp-radio/src/wifi/os_adapter/mod.rs#L1420-L1443) передаёт событие, задержку и длительность через `coex_wifi_request`. Есть отдельные функции освобождения радио и сообщения о смене канала. | `s3_coex_wifi_allowed` проверяет оставшееся время перед передачей и перестройкой частоты. Запрос, который не помещается в окно, можно отложить. |
| Связь с BLE | [Адаптер ESP32-S3](https://github.com/esp-rs/esp-hal/blob/f769fcd27056b0837febe4209f3bae78ed764561/esp-radio/src/ble/os_adapter_esp32c3_s3.rs#L170-L189) регистрирует обработчик Bluetooth и получает динамические приоритеты, период и фазу. [Контроллер](https://github.com/esp-rs/esp-hal/blob/f769fcd27056b0837febe4209f3bae78ed764561/esp-radio/src/ble/btdm.rs#L258-L271) передаёт изменения состояния. | В `g_s3_osi_funcs` по смещениям +176…+200 стоят заглушки. Собственный планировщик в `ble_s3_rom_init.inc` проверяет прерывания RWBLE, таблицу событий контроллера, активность LLCP и интервал соединения. |
| Выбор расписания | [Espressif](https://github.com/espressif/esp-idf/blob/v5.5/docs/en/api-guides/coexist.rst#L185-L214) описывает разные режимы для поиска, подключения и установленной связи. В последнем случае период связан с ожидаемым временем маяка точки доступа (TBTT). Приоритет отдельных событий может меняться. | При интервале BLE от 25 мс планировщик ориентируется на события BLE. Для короткого или неизвестного интервала остаётся фиксированное расписание. Привязка к TBTT отсутствует. |

Наличие заглушек показывает различие архитектур. По статическому анализу нельзя установить, как часто ROM вызывает каждую из этих функций на конкретной плате и какой механизм связан с наблюдаемым обрывом.

## Сколько занимает арбитр

Контрольные суммы обоих скачанных пакетов сверены с Cargo.lock. У файла `libs/libcoexist.a` из пакета для ESP32-S3 размер 109 824 байта. SHA-256 равен `6f118a37c2a495b8d114f345dd9d05e19e205ff416346c1e89865cabfd1bed63`.

| Измерение с Xtensa ESP-ELF 15.2.0 | text | data | bss |
|---|---:|---:|---:|
| Сумма всех объектных файлов архива | 8 989 | 750 | 10 |
| Пробная частичная линковка функций ниже | 6 420 | 303 | 2 |

Второе измерение даёт 6 725 байт секций, включая 2 байта BSS. В нём остаются 12 неразрешённых символов. Это ориентир для оценки ядра. Итоговый расход flash и RAM зависит от адаптера, обработчиков, выравнивания и драйверов. В `libbtdm_app.a` отдельно присутствуют `coex_schm.o`, `rf_coexist.o` и `rf_coexist_hook.o`. В `libpp.a` есть функции `pm_coex_tbtt_process`, `pm_coex_update_rx_beacon_pti` и `pp_coex_tx_request`.

[Таблица ROM ESP32-S3](https://github.com/espressif/esp-idf/blob/v5.5/components/esp_rom/esp32s3/ld/esp32s3.rom.ld#L1189-L1219) содержит часть функций и указатели на состояние арбитра. Это подтверждается отладочным ELF Espressif для S3 rev0. Для запуска нужны инициализация таблиц, [адаптер таймеров и синхронизации](https://github.com/espressif/esp-idf/blob/v5.5/components/esp_coex/esp32s3/esp_coex_adapter.c#L234-L256), обработчики со стороны обоих драйверов. Список полей адаптера зависит от версии. Прямая подстановка адресов ROM вместо заглушек оставила бы неинициализированные указатели. В прошивку не добавлены бинарные модули Espressif.

Для воспроизведения измерения в отдельном каталоге укажите путь к архиву, извлечённому из [пакета](https://crates.io/crates/esp-wifi-sys-esp32s3/0.3.0). Команда создаёт перемещаемый объект для оценки размера.

```sh
lib=esp-wifi-sys-esp32s3-0.3.0/libs/libcoexist.a
xtensa-esp32s3-elf-size -t "$lib"
xtensa-esp32s3-elf-ld -r --gc-sections \
  -u esp_coex_adapter_register -u coex_pre_init -u coex_init -u coex_enable \
  -u coex_disable -u coex_deinit -u coex_wifi_request -u coex_wifi_release \
  -u coex_wifi_channel_set -u coex_schm_register_callback \
  -u coex_schm_status_bit_set -u coex_schm_status_bit_clear \
  -u coex_schm_curr_phase_get -u coex_schm_curr_period_get \
  -u coex_schm_interval_get -u coex_schm_interval_set \
  -u coex_event_duration_get -u coex_pti_get -u coex_schm_process_restart \
  -u coex_register_start_cb -u coex_schm_get_phase_by_idx \
  -u coex_schm_flexible_period_set -u coex_schm_flexible_period_get \
  -o coex_api_probe.o "$lib"
xtensa-esp32s3-elf-size coex_api_probe.o
xtensa-esp32s3-elf-nm -u coex_api_probe.o
```

## Что проверено

В версии `9a77641` передача пакета учитывала срок окончания окна Wi-Fi, а смена канала проверяла только владельца радио. Тест в `tests/test_coex_xtensa.c` начал передачу на канале 1 и запросил канал 6 до её завершения. Старая версия запустила повторную настройку частоты при занятом передатчике. Исправленная версия дожидается конца передачи. Проверяется также смена канала при оставшихся 5 мс и во время служебного обмена BLE.

Бюджет на перестройку частоты в 8 мс следует из устройства драйвера ommesh-fw. Функция `s3_set_chan_freq_sw_start` допускает три попытки с двумя ожиданиями по 1 мс. Остальные 2 мс дают запас на округление и сопутствующие операции. Это расчётная величина для допуска операции. Фактическое время на Heltec V4 ещё предстоит измерить.

Тест `python tools/verify_all.py --only-qemu --suite coex` исполняет планировщик, проверку смены канала и очередь на Xtensa с имитацией периферии. На плате сравните [нагрузочные отчёты](CLI_COMMANDS.md) при неизменном канале, а затем отдельно при переподключении Wi-Fi с удержанием BLE. Во втором сценарии потеря IP ожидаема. Проверяйте, сохранилось ли соединение BLE, и отмечайте время восстановления Wi-Fi. Если сбой происходит при стабильном канале, одной защитой перестройки его объяснить нельзя.

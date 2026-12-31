# Справочник консольных команд CLI — `ommesh-fw`

> **Веб-версия справочника с интерактивным поиском и консолью:** **[fw.ommesh.ru/commands](https://fw.ommesh.ru/commands)**
>
> Этот документ составлен напрямую по исходному коду прошивки `ommesh-fw` (`src/core/*`, `src/proto/*`, `src/net/*`, `src/ota/*`, `src/app/*`, `boards/*/board.S`) и охватывает все **218 команд** (включая пары `get`/`set`, подкоманды, алиасы и проводную диагностику `$OMMESH,*`), **5 пользовательских переменных компаньона** (`CMD_GET/SET_CUSTOM_VAR`) и **25 версионированных возможностей протокола MCEP v4 (`0x70`)**.

---

## 1. Роли, транспорты и форматы ответов

### Обозначения ролей и каналов доступа

| Код | Роль и транспорт |
|---|---|
| `r` | **Repeater** — работает по USB Serial, удалённой зашифрованной LoRa-админке (`PERM_ACL_ADMIN`) и BLE NUS (если не отмечено «только Serial») |
| `u` | **Repeater (только USB / проводной Serial)** — отклоняется по LoRa и BLE |
| `l` | **Repeater (только LoRa-админка)** — использует метку времени пакета отправителя (`sender_ts`) |
| `m` | **Room Server** — режим встроенной комнаты на репитере (`set room on`); наследует CLI репитера, кроме команд с явными переопределениями комнаты |
| `c` | **Companion** — выполняется **только** через бинарный кадр `CMD_RUN_CLI_COMMAND (66 / 0x42)` по USB Serial (`serial=1`) или BLE NUS (`serial=0`), а также по LoRa `TXT_TYPE_CLI_COMMAND (3)` от контактов с флагом `MC_CONTACT_FLAG_REMOTE_CLI (0x10)` (`serial=0`) |

> **Важные ограничения транспортов Companion:**
> - Проводной USB-порт Companion **не** принимает обычный текстовый CLI (разбираются только бинарные кадры `<`, строки NMEA / `$OMMESH,*` и точная команда `reset` в режиме восстановления идентичности ProMicro).
> - На ESP32 в роли Companion порт **Wi-Fi TCP `:5000`** по умолчанию работает только в сервисном режиме (`wifi.tcp = off`). После явного включения командой **`set wifi.tcp on`** (сохраняется во flash, применяется сразу) порт принимает кадры USB-протокола: после `CMD_DEVICE_QUERY` и `CMD_APP_START` доступны `SELF_INFO`, контакты, каналы, сообщения и push-уведомления; Ommesh может отслеживать отправку по токену через `MCEP_SUB_TX_QUEUE_SEND` и `MCEP_SUB_TX_QUEUE`. Включайте только в доверенной локальной сети: TCP не требует сопряжения и передаёт данные (включая параметры каналов) открытым текстом. Одновременно обслуживается один TCP-клиент; у BLE и USB остаются отдельные маршруты ответов; очередь сообщений общая.
> - Через TCP не выдаётся PIN. Недоступны CLI, экспорт и импорт закрытого ключа, подпись, смена PIN, перезагрузка и сброс. В роли Repeater порт остаётся сервисным. В обеих ролях поддерживаются `CMD_DEVICE_QUERY`, `MCEP_SUB_INFO`, `MCEP_SUB_SCREEN` и OTA. Команда `fw tcp` открывает OTA на 15 минут. Для `OTA_INFO` окно не требуется.
> - **Префикс-эхо `NN|`:** и Repeater, и Companion поддерживают 2-символьный тег с `|` (например, `01|ver` → `01|ommesh-fw 1`).

### Форматы версий и идентификации

| Источник / Команда | Точный формат ответа |
|---|---|
| `ver` (Repeater и Companion) | `ommesh-fw <N>` (без префикса `> `, например `ommesh-fw 1`, `ommesh-fw D302`, `ommesh-fw S1`) |
| `board` (Repeater) | Слаг платы в нижнем регистре: `promicro`, `t-echo`, `t114`, `t096`, `mesh-pocket`, `xiao-c6`, `heltec-v4` (`heltec-v4.3` при `KCT8103L`), `heltec-v3`, `heltec-paper`, `t3s3` |
| `board` (Companion) | На `heltec-v4`: `heltec-v4` / `heltec-v4.3`; на остальных 9 платах — строка производителя `mfr_ptr` (`ProMicro (ommesh-fw)`, `T-Echo (ommesh-fw)`, `Heltec-T114 (ommesh-fw)`, `Heltec-T096 (ommesh-fw)`, `MeshPocket (ommesh-fw)`, `XIAO ESP32-C6 LR2021`, `ommesh-fw ESP32-S3`) |
| `mcep` (алиас `mcrs`) | `> MCEP v4 (<ver> local, <board_slug>/<repeater\|companion>, <N> features)` |
| `mcep features` (алиас `get features`) | `> <имя>:<версия> ...` (например `> screen:1 led:1 adc_mult:1 ota:1 ...`) |
| MQTT JSON (`mqtt_uplink.c`) | `"firmware_version": "ommesh-fw #<N>"`, `"client_version": "<git-short-sha>"` (тогда как CLI `get mqtt.client_version` возвращает `> ommesh-fw <N>`) |

### Как различить Heltec V4 и V4.3

При запуске прошивка определяет тип усилителя (FEM) по уровню сигнала на GPIO2. Настройка
`radio.fem.rxgain` на название модели не влияет.

| FEM | `board` и плата в ответе `mcep` / `mcrs` | `DEVICE_INFO` и поле `model` в MQTT `/status` |
|---|---|---|
| GC1109 (V4.0 и V4.2) | `heltec-v4` | `Heltec V4 OLED` |
| KCT8103L (V4.3) | `heltec-v4.3` | `Heltec V4.3 OLED` |

Наблюдатели в Ommesh и MeshCoreTel используют те же названия с `OLED`.

Репитер и компаньон возвращают модель по USB, BLE и Wi-Fi TCP `:5000` в ответ на
`CMD_DEVICE_QUERY`. Для проверки статистики Ommesh и MeshCoreTel после обновления
репитера отправьте `send mqtt.status` и проверьте модель наблюдателя на подключённых сайтах.
В бинарном ответе `MCEP_SUB_INFO` обе версии возвращают ID платы `1`.
Для обновления обеих версий используется один образ `heltec-v4` на каждую роль.

### Обозначения перезагрузки
- **Нет** — применяется сразу (либо в RAM / без перезагрузки).
- **Вручную** — сохраняется во flash, вступает в силу после команды `reboot` или сброса питания.
- **Авто** — узел автоматически перезагружается (на репитере для сетевых/MQTT настроек — отложенно через ~3 с; для `reboot`/`clkreboot`/`erase`/`fw update`/`fw install`/`fw rollback` — сразу после отправки ответа).

---

## 2. Протокол MCEP v4 (`0x70`) и матрица плат

В `ommesh-fw` устаревшие 32-битные битовые маски `CAP_*` заменены на **версионированный список возможностей MCEP v4**, возвращаемый в `MCEP_SUB_INFO` (`0x70 0x00`):

```text
[0x70, 0x00, ver=4, mcep_board_id(u8), role(1=rptr|2=comp), fw_counter(u32 LE),
 ver_len(u8), ver_str(L байт), feat_count(u8), (feat_id(u8), feat_ver(u8)) × feat_count]
```

### Все 25 возможностей MCEP v4 (`MCEP_FEAT_*`)

| ID | Hex | Имя CLI | Вер. | Роли | Условие / Платы |
|---:|---|---|---:|---|---|
| 1 | `0x01` | `screen` | 1 | `r, c` | `HW_CAP_SCREEN` (все платы, кроме `xiao-c6`) |
| 2 | `0x02` | `led` | 1 | `r, c` | `HW_CAP_LED` (все 10 плат) |
| 3 | `0x03` | `gps` | 1 | `r, c` | `HW_CAP_GPS` (`t-echo`, `t114`, `heltec-v4`) |
| 4 | `0x04` | `wifi` | 1 | `r, c` | `HW_CAP_WIFI` (`xiao-c6`, `heltec-v4`, `heltec-v3`, `heltec-paper`, `t3s3`) |
| 5 | `0x05` | `fem_lna` | 1 | `r, c` | `HW_CAP_FEM_LNA` (`t096`, `heltec-v4`; управление LNA `radio.fem.rxgain` активно на `t096` и `heltec-v4.3` с `KCT8103L`) |
| 6 | `0x06` | `adc_mult` | 1 | `r, c` | `HW_CAP_ADC_MULT` (все платы, кроме `xiao-c6`) |
| 7 | `0x07` | `ota` | 1 | `r, c` | Все платы |
| 8 | `0x08` | `rollback` | 1 | `r, c` | Объявляется в `SUB_INFO`; фактический `fw rollback` поддерживается только на платах с `HW_CAP_OTA_ROLLBACK` (ESP32-S3, ESP32-C6, `t-echo`) |
| 9 | `0x09` | `timesync` | 1 | `r, c` | Все платы |
| 10 | `0x0A` | `sensors` | 1 | `r, c` | Все платы |
| 11 | `0x0B` | `room` | 1 | `m` | Динамически: репитер с активным режимом `Room Server` |
| 12 | `0x0C` | `ble_ota` | 1 | `r` | Все репитеры |
| 13 | `0x0D` | `wifi_ota` | 1 | `r` | Репитеры с `HW_CAP_WIFI` |
| 14 | `0x0E` | `powersave` | 1 | `r, c` | Все платы |
| 15 | `0x0F` | `mqtt` | 1 | `r` | Репитеры с `HW_CAP_WIFI` |
| 16 | `0x10` | `peer_data` | 1 | `c` | Все компаньоны (`0x70 0x01/0x02`) |
| 17 | `0x11` | `acl_pages` | 1 | `r` | Все репитеры (`0x70 0x04`) |
| 18 | `0x12` | `alerts` | 1 | `c` | Все 10 компаньонов (`MC_ALERT_FEATURE`) |
| 19 | `0x13` | `alert_piezo` | 1 | `c` | Все компаньоны, кроме `heltec-paper` |
| 20 | `0x14` | `alert_ext_led` | 1 | `c` | Все компаньоны, кроме `mesh-pocket` и `heltec-paper` |
| 21 | `0x15` | `alert_focus` | 1 | `c` | BLE-фокус (`0x70 0x07`); все компаньоны, кроме `heltec-paper` |
| 22 | `0x16` | `alert_reminder` | 1 | `c` | Оффлайн-напоминание; все компаньоны, кроме `heltec-paper` |
| 23 | `0x17` | `tx_queue` | 1 | `c` | Все компаньоны (`0x70 0x09/0x0A`) |
| 24 | `0x18` | `spooler` | 2 | `r` | Динамически: репитеры ESP32 с отформатированным и включённым Spooler (`MCSP v2.3`) |
| 25 | `0x19` | `spooler_client` | 2 | `c` | Все компаньоны (прокси `MCEP_SUB_MCSP 0x70 0x0B`) |

### Матрица 10 поддерживаемых плат

| Плата (`board`) | Релизный слаг | `mcep_id` | МК / Архитектура | Радио (TX по умолч.) | Экран | Роли | Откат OTA | Ключевые возможности |
|---|---|---:|---|---|---|---|---:|---|
| `promicro` | `promicro` | 5 | nRF52840 / ARM | SX1262 (22 дБм) | SSD1306 OLED | `r, c` | Нет | BLE, ADC, Piezo, Ext LED |
| `t-echo` | `t-echo` | 4 | nRF52840 / ARM | SX1262 (22 дБм) | SSD1681 EPD | `r, c` | **Да (QSPI)** | BLE, GPS, QSPI, Touch, ADC, Piezo, Ext LED |
| `t114` | `heltec-t114` | 7 | nRF52840 / ARM | SX1262 (22 дБм) | ST7789 TFT | `r, c` | Нет | BLE, GPS, ADC, Piezo, Ext LED |
| `t096` | `heltec-t096` | 9 | nRF52840 / ARM | SX1262 + KCT8103L (9 дБм) | ST7735 TFT | `c` | Нет | BLE, FEM LNA, ADC, Piezo, Ext LED |
| `mesh-pocket` | `heltec-mesh-pocket` | 10 | nRF52840 / ARM | SX1262 (22 дБм) | SSD1680 EPD | `c` | Нет | BLE, ADC, Piezo *(нет Ext LED)* |
| `xiao-c6` | `xiao-c6` | 3 | ESP32-C6 / RV32 | LR2021 (22 дБм) | *(headless)* | `r, c` | **Да (Dual)** | Wi-Fi, BLE, Spooler, Piezo, Ext LED *(нет экрана/ADC/GPS)* |
| `heltec-v4` | `heltec-v4` | 1 | ESP32-S3 / Xtensa | SX1262 + FEM (10 дБм) | SSD1306 OLED | `r, c` | **Да (Dual)** | Wi-Fi, BLE, GPS, FEM (`V4.3` LNA), ADC, Spooler, Piezo, Ext LED |
| `heltec-v3` | `heltec-v3` | 2 | ESP32-S3 / Xtensa | SX1262 (22 дБм) | SSD1306 OLED | `r, c` | **Да (Dual)** | Wi-Fi, BLE, ADC, Spooler, Piezo, Ext LED |
| `heltec-paper` | `heltec-paper` | 6 | ESP32-S3 / Xtensa | SX1262 (22 дБм) | SSD1682 EPD | `r, c` | **Да (Dual)** | Wi-Fi, BLE, ADC, Spooler *(нет Piezo/Ext LED/I2C)* |
| `t3s3` | `t3s3` | 8 | ESP32-S3 / Xtensa | SX1262 (22 дБм) | SSD1306 OLED | `r, c` | **Да (Dual)** | Wi-Fi, BLE, ADC, Spooler, Piezo, Ext LED |

---

## 3. Команды CLI по группам

### 3.1 Система и идентификация (17 команд)

| Команда / `get` / `set` (алиасы) | Роли | Аргументы и диапазон | По умолч. | Ребут | Примечания |
|---|---|---|---|---|---|
| `ver` | `r, m, c` | — | — | Нет | Выводит `ommesh-fw <N>` (без `> `) |
| `board` | `r, m, c` | — | — | Нет | Слаг платы на репитере (`heltec-v4.3` при KCT8103L); на компаньоне — `mfr_ptr` (кроме V4) |
| `mcep` *(алиас `mcrs`)* | `r, m, c` | — | — | Нет | Информация MCEP v4: версия, плата/роль, число фич |
| `mcep features` *(алиас `get features`)* | `r, m, c` | — | — | Нет | Список активных `имя:версия` из `MCEP_SUB_INFO` |
| `get role` | `r, m` | — | `repeater` | Нет | `> repeater` или `> room_server` |
| `get name` / `set name <name>` | `r, m, c` | 1..31 симв., запрещены `[]:\,?*` и `<0x20`/`0x7F` | имя платы | Нет | Отображаемое имя узла в анонсах |
| `get public.key` | `r, m` | — | сгенерирован | Нет | 64 hex-символа (32 Б Ed25519) |
| `get prv.key` / `set prv.key <128-hex>` | `u` | 128 hex-симв. (64 Б clamped Ed25519) | сгенерирован | Вручную | **Только USB Serial репитера.** Применяется в RAM сразу, сохраняет идентичность |
| `get owner.info` / `set owner.info [text]` | `r, m` | 0..127 симв. (`\|` → перенос строки) | `""` | Нет | Без аргумента очищает поле |
| `get prefs.status` | `c` | — | — | Нет | Показывает флаги несохранённых настроек компаньона |
| `prefs save` | `c` | — | — | Нет | Принудительно сохраняет грязные настройки компаньона во flash |
| `get bootloader.ver` | `r, m` | — | `0` | Нет | Заглушка совместимости (`> 0`) |
| `reboot` | `r, m, c` | — | — | Авто | Перезагрузка узла (`~10s offline`) |
| `clkreboot` | `r, m` | — | — | Авто | Сбрасывает RTC до `1715806200` (UNKNOWN), сохраняет и перезагружает |
| `poweroff` *(алиас `shutdown`)* | `r, m, c` | — | — | Нет | Переход в глубокий сон / выключение питания |
| `erase` | `u` | — | — | Авто | **Только USB Serial репитера.** Стирает flash-настройки и перезагружает с паролем `password` |
| `reset` | `c` *(recovery)* | — | — | Авто | **Только ProMicro Companion в режиме USB-восстановления идентичности** (`docs/PROMICRO_IDENTITY_RECOVERY.md`) |

---

### 3.2 Радио и тайминги (19 команд)

| Команда / `get` / `set` | Роли | Аргументы и диапазон | По умолч. | Ребут | Требования / Примечания |
|---|---|---|---|---|---|
| `get radio` / `set radio <f>,<bw>,<sf>,<cr>` | `r, m, c` | `f`: 150..2500 МГц; `bw`: SX1262 (7.8–500 кГц) / LR2021 (31.25–500 кГц), допуск ±250 Гц; `sf`: 5..12; `cr`: 5..8 | `869.618,62.5,8,5` | Нет | Отвечает `OK - reboot to apply` для совместимости, но применяет на лету через `NODE_FLAG_RADIO_DIRTY`; отменяет `tempradio` |
| `tempradio <f>,<bw>,<sf>,<cr>,<mins>` | `r, m` | те же параметры радио; `mins`: 1..65535 | — | Нет | Временные радиопараметры на `<mins>` минут с автовозвратом |
| `get freq` / `set freq <mhz>` | `r, m, c` | Repeater: 150..2500 МГц (**только Serial**); Companion: 150..960 МГц | `869.618` | Нет | `get freq` везде; `set freq` на репитере только по Serial (`NODE_FLAG_RADIO_DIRTY`) |
| `get tx` / `set tx <dbm>` | `r, m, c` | `-9..22` дБм | `22` (`10` V4, `9` T096) | Нет | Применяется на лету через `NODE_FLAG_RADIO_DIRTY` |
| `get af` / `set af <factor>` | `r, m, c` | `0..9` (до 3 знаков после точки) | `1` (50% duty) | Нет | Airtime factor (`duty = 100 / (1 + af)%`); общее поле с `dutycycle` |
| `get dutycycle` / `set dutycycle <pct>` | `r, m, c` | `1..100` % (до 1 знака после точки) | `50.0%` | Нет | Пересчитывает `af` (округляет делитель вверх, не превышая лимит; `1%` задаёт `af=99`) |
| `get int.thresh` / `set int.thresh <val>` | `r, m, c` | `0..255` (дБ над шумовой полкой) | `0` | Нет | Порог помехи при анализе канала |
| `get cad` / `set cad <on\|off\|1\|0>` | `r, m, c` | `on\|off\|1\|0` | `off` | Нет | Channel Activity Detection перед передачей |
| `get radio.rxgain` / `set radio.rxgain <on\|off\|1\|0>` | `r, m, c` | `on\|off\|1\|0` | `on` | Нет | Повышенное усиление приёмника трансивера (SX1262/LR2021) |
| `get radio.fem.rxgain` / `set radio.fem.rxgain <on\|off\|1\|0>` | `r, m, c` | `on\|off\|1\|0` | `off` | Нет | **Только `heltec-v4.3` (KCT8103L) и `t096`** (`fem_lna`). На V4.0/4.2 (GC1109) и др. платах — `Error: unsupported` |
| `get radio.fem.txgain` / `set radio.fem.txgain <val>` | `r, m, c` | — | — | Нет | Заглушка совместимости: всегда `Error: unsupported` |
| `get rxdelay` / `set rxdelay <val>` | `r, m, c` | `0..20` (дробное, до 3 знаков) | `0.0` | Нет | Базовый коэффициент задержки приёма/ретрансляции по оценке SNR |
| `get txdelay` / `set txdelay <val>` | `r, m, c` | `0..2` (дробное, до 3 знаков) | `0.5` | Нет | Коэффициент задержки ретрансляции FLOOD |
| `get direct.txdelay` / `set direct.txdelay <val>` | `r, m, c` | `0..2` (дробное, до 3 знаков) | `0.3` | Нет | Коэффициент задержки прямой пересылки DIRECT |
| `get agc.reset.interval` / `set agc.reset.interval <secs>` | `r, m, c` | `0..1020` с (округляется вниз до кратного 4) | `0` | Нет | Периодический сброс AGC приёмника |
| `get multi.acks` / `set multi.acks <0\|1>` | `r, m, c` | `0\|1` | `0` | Нет | Дополнительные повторные ACK |
| `get max.resend` / `set max.resend <0..3>` | `r, m, c` | `0..3` | `2` | Нет | Повторы прямых отправок; `get` выводит также счётчик и % повторов |
| `get dyncr` / `set dyncr <on\|off>` | `r, m` | `on\|off` | `off` | Нет | Динамический CR по запасу SNR (`≥+15 дБ → 4/5`, `<+7 дБ → 4/8`) |
| `get extra.sf` | `r, m` | — | — | Нет | Заглушка совместимости (`No extra SF configured`) |

---

### 3.3 Маршрутизация, анонсы и соседи (19 команд)

| Команда / `get` / `set` (алиасы) | Роли | Аргументы и диапазон | По умолч. | Ребут | Примечания |
|---|---|---|---|---|---|
| `get repeat` / `set repeat <on\|off>` | `r, m, c` | `on\|off` | `on` (r), `off` (c) | Нет | Включение ретрансляции. В Room Server `set repeat on` возвращает `ERR - repeat now deprecated` |
| `get flood.max` / `set flood.max <0..64>` | `r, m, c` | `0..64` | `63` (r), `64` (c) | Нет | Максимум хопов для ретрансляции FLOOD |
| `get flood.max.unscoped` / `set flood.max.unscoped <0..64>` | `r, m` | `0..64` | `0` (без отд. лимита) | Нет | Лимит хопов для пакетов без области (Scope 0) |
| `get flood.max.advert` / `set flood.max.advert <0..64>` | `r, m` | `0..64` | `0` (без отд. лимита) | Нет | Лимит хопов для FLOOD-анонсов `ADVERT` |
| `get flood.ttl` / `set flood.ttl <off\|0..63>` | `r, m` | `off` \| `0` \| `1..63` | `off` (0) | Нет | Верхнее ограничение TTL flood-пакетов |
| `get seen.size` / `set seen.size <160..512\|default>` | `r, m` | `160..512` или `default` (`160`) | `160` | Нет | Размер окна фильтра дубликатов (таблица до 512 слотов) |
| `get loop.detect` / `set loop.detect <mode>` | `r, m` | `off\|minimal\|moderate\|strict` | `off` | Нет | Чувствительность детектора петель FLOOD |
| `get path.hash.mode` / `set path.hash.mode <0\|1\|2>` | `r, m, c` | `0` (1 Б), `1` (2 Б), `2` (3 Б) | `1` (2 Б) | Нет | Размер хеша хопа в маршрутах (значение `3` отклоняется) |
| `get advert.interval` / `set advert.interval <mins>` | `r, m, c` | `0` (выкл) или `60..240` мин (кратно 2) | `0` | Нет | Периодический локальный 0-hop анонс |
| `get flood.advert.interval` / `set flood.advert.interval <hrs>` | `r, m, c` | `0` (выкл) или `3..168` ч | `47` (r), `0` (c) | Нет | Периодический FLOOD-анонс |
| `get advert.loc` / `set advert.loc <mode>` *(алиас `gps advert`)* | `r, m, c` | `none\|share\|prefs` | `prefs` (r), `none` (c) | Нет | Политика координат в анонсах (`none` — скрыть, `share` — GPS/prefs, `prefs` — заданные) |
| `advert` | `r, m` | — | — | Нет | Отправить внеочередной FLOOD-анонс |
| `advert.zerohop` | `r, m, c` | — | — | Нет | Отправить локальный 0-hop анонс |
| `neighbors` | `r` | — | — | Нет | Список прямых соседей (префикс ключа, возраст, SNR). В Room Server — `not supported` |
| `neighbors.clear` *(алиас `neighbor.remove` без арг.)* | `r, m` | — | — | Нет | Очистить всю таблицу соседей |
| `neighbor.remove <hex_prefix>` | `r, m` | чётный hex-префикс (2..64 симв.) | — | Нет | Удалить соседа по префиксу публичного ключа |
| `discover.neighbors` | `r` | без аргументов | — | Нет | Отправить 0-hop `DISCOVER_REQ`. В Room Server — `Unknown command` |
| `get rtpath` / `set rtpath <on\|off>` | `c` | `on\|off` | `on` | Нет | Взаимная оптимизация обратного маршрута компаньона |
| `get flood.guard` / `set flood.guard <on\|off\|1\|0>` | `c` | `on\|off\|1\|0` | `off` | Нет | Защита от флуда (дедуп `PEER_DATA`, лимит `PATH+ACK`, защита коротких маршрутов). Также custom var `flood_guard` |

---

### 3.4 Доступ, пароли и ACL (6 команд)

| Команда / `get` / `set` | Роли | Аргументы и диапазон | По умолч. | Ребут | Примечания |
|---|---|---|---|---|---|
| `password <new_pw>` | `r, m` | 1..15 симв., не совпадает с `guest`/`ro` | `password` | Нет | Смена пароля администратора (`get password` отсутствует) |
| `get guest.password` / `set guest.password [pw]` | `r, m` | 0..15 симв. (без арг. — очистить) | `""` | Нет | Пароль гостевого доступа (`PERM_ACL_GUEST`) |
| `get ro.password` / `set ro.password [pw]` | `r, m` | 0..15 симв. (без арг. — очистить) | `""` | Нет | Read-only пароль (`PERM_ACL_RO = 2`, даёт подписку на телеметрию) |
| `get allow.read.only` / `set allow.read.only <on\|off>` | `r, m` | `on\|off` | `off` | Нет | Разрешить гостевой / read-only вход |
| `get acl` | `u` | — | — | Нет | **Только USB Serial репитера** (`acl_pages`). Удалённые клиенты используют бинарный `MCEP 0x70 0x04` |
| `setperm <pubkey_hex> <perm>` | `r, m` | ключ 12..64 hex; `perm`: `0` (отозвать), `1` (guest), `2` (ro), `3` (admin) | — | Нет | До 16 записей ACL. По Serial также сбрасывает `last_ts` ключа |

---

### 3.5 Встроенный Room Server (4 команды)

| Команда / `get` / `set` (алиасы) | Роли | Аргументы и диапазон | По умолч. | Ребут | Примечания |
|---|---|---|---|---|---|
| `get room` / `set room <on\|off>` | `r, m` | `on\|off` | `off` | Вручную | Включает роль `Room Server` (`MC_ADV_TYPE_ROOM`, MCEP `room:1`) при следующей загрузке |
| `room.post <msg>` *(алиас `room post`)* | `u, m` | непустой текст | — | Нет | Публикует сообщение в кольцевой буфер комнаты (обработчик Serial `app_repeater.c`) |
| `room.stats` *(алиас `room stats`)* | `u, m` | — | — | Нет | Статистика постов и подписчиков комнаты |
| `room.clear` *(алиас `room clear`)* | `u, m` | — | — | Нет | Очистить историю постов комнаты |

---

### 3.6 Регионы (12 команд — только Repeater / Room Server)

| Команда | Роли | Аргументы и диапазон | По умолч. | Ребут | Примечания |
|---|---|---|---|---|---|
| `region` | `r, m` | — | — | Нет | Вывести текущее дерево регионов и флаги flood |
| `region load` | `r, m` | многострочный ввод до пустой строки | — | Нет | Пакетная загрузка иерархии регионов с отступами |
| `region save` | `r, m` | — | — | Нет | Пометить таблицу регионов для сохранения во flash |
| `region put <name> [parent]` | `r, m` | имя (напр. `#ru`), опц. родитель (`#eu`) | — | Нет | Добавить или обновить регион |
| `region remove <name>` | `r, m` | имя листового региона (без потомков) | — | Нет | Удалить регион |
| `region get <name>` | `r, m` | имя региона или `*` | — | Нет | Показать родителя и разрешение flood |
| `region allowf <name\|*>` | `r, m` | имя региона или `*` | — | Нет | Разрешить flood-ретрансляцию для региона |
| `region denyf <name\|*>` | `r, m` | имя региона или `*` | — | Нет | Запретить flood-ретрансляцию для региона |
| `region home [name]` | `r, m` | имя существующего региона | `*` | Нет | Получить или задать домашний регион |
| `region default [name\|<null>]` | `r, m` | имя региона или `<null>` для сброса | `<null>` | Нет | Получить или задать область flood по умолчанию |
| `region list [allowed\|denied]` | `r, m` | `allowed` \| `denied` | — | Нет | Список регионов с фильтром по разрешению flood |
| `region def <entries>` | `r, m` | определения через `\|` (напр. `#a #b\|#a #c`) | — | Нет | Однострочная пакетная загрузка регионов |

---

### 3.7 Часы, TimeSync и TimeServe (12 команд)

| Команда / `get` / `set` | Роли | Аргументы и диапазон | По умолч. | Ребут | Требования / Примечания |
|---|---|---|---|---|---|
| `clock` | `r, m` | — | — | Нет | Текущие дата и время UTC по `node->rtc_sec` |
| `clock sync` | `l, m` | использует `sender_ts` из LoRa-пакета | — | Нет | Только вперёд (при `TRUSTED` не более `+86400 с`, `< 2100-01-01`). По Serial `sender_ts=0` → ошибка |
| `time <unix_epoch_sec>` | `r, m` | Serial: `1715806201..4102444799` (можно назад); LoRa: только вперёд | — | Нет | Прямая установка часов UTC |
| `time sync` | `r, m, c` | — | — | Нет | Отправить подписанный `ANON_REQ` TimeSync (`meshcore-time/1`) |
| `get time.sync` / `set time.sync <mode>` | `r, m, c` | `off\|0\|listen\|1\|auto\|2` | `listen` (1) | Нет | Режим подписанной синхронизации времени. Также custom var `time_sync` |
| `get time.status` | `r, m, c` | — | — | Нет | Состояние часов (`unknown`/`approx`/`trusted`), режим, число шлюзов |
| `get tz.offset` / `set tz.offset <hrs>` | `r, m, c` | `-12..+14` ч с шагом `0.25` (напр. `-3.5`, `5.75`, `6`) | `0` | Нет | Смещение часового пояса для часов на экране и тихих часов оповещений |
| `get time.key` / `set time.key <64-hex\|default>` | `r, m` | 64 hex-симв. (Ed25519 pubkey) или `default` | ключ `nw.ommesh.ru` | Нет | `get` везде; **`set time.key` — только USB Serial** |
| `get time.serve` / `set time.serve <on\|off\|1\|0>` | `r, m` | `on\|off\|1\|0` | `off` | Нет | **Wi-Fi.** Шлюз TimeServe (рассылка маяков `#time` и ответы `ANON_REQ`) |
| `get time.beacon` / `set time.beacon <0..24>` | `r, m` | `0` (выкл) или `1..24` маяков/сутки | `4` | Нет | **Wi-Fi.** Частота подписанных маяков `#time` |
| `get time.server` / `set time.server <host[:port]>` | `r, m` | 1..63 симв. `host[:port]` | `nw.ommesh.ru` | Нет | **Wi-Fi.** HTTP-сервер подписанных токенов `meshcore-time/1` |
| `time beacon` | `r, m` | — | — | Нет | **Wi-Fi.** Немедленно запросить токен и отправить маяк `#time` |

---

### 3.8 GPS и координаты (12 команд)

| Команда / `get` / `set` (алиасы) | Роли | Аргументы и диапазон | По умолч. | Ребут | Требования / Примечания |
|---|---|---|---|---|---|
| `get lat` / `set lat <deg>` | `r, m, c` | `-90.0..90.0` (десятичные градусы) | `0.000000` | Нет | Широта узла |
| `get lon` / `set lon <deg>` | `r, m, c` | `-180.0..180.0` (десятичные градусы) | `0.000000` | Нет | Долгота узла |
| `gps` | `r, m, c` | — | `off` (r), `on` (c) | Нет | **GPS.** Статус: `> off` / `> on (active)` / `> on (waiting)` |
| `gps on` | `r, m, c` | — | — | Нет | **GPS.** Включить приёмник и запросить фикс + синхронизацию часов |
| `gps off` | `r, m, c` | — | — | Нет | **GPS.** Выключить приёмник |
| `gps period [dur]` | `r, m, c` | `0` (постоянно) или `1..86400s` (`s`, `m` ≤1440, `h` ≤24) | `0s` | Нет | **GPS.** Период пробуждения GPS |
| `gps firstfix [dur]` | `r, m, c` | `0` (без лимита) или `1..86400s` (`s`/`m`/`h`) | `3600s` | Нет | **GPS.** Таймаут холодного старта до сна |
| `gps once` *(алиас `gps once -s`)* | `r, m, c` | опц. `-s` (с синхронизацией RTC) | — | Нет | **GPS.** Однократный поиск фикса с последующим сном |
| `gps sync` | `r, m, c` | — | — | Нет | **GPS.** Синхронизировать RTC по следующему валидному кадру RMC |
| `gps setloc` | `r, m, c` | — | — | Нет | **GPS.** Сохранить текущий GPS-фикс в `lat`/`lon` (`ok` или `no fix`) |
| `gps diag` | `r, m, c` | — | — | Нет | **GPS.** Диагностика: `req:<0\|1> fix:<0\|1> sats:<N> [rx:<Б> nmea:<N>]` |
| `gps interval [1..24]` | `r, m` | `1..24` ч | `6 h` | Нет | **GPS.** Периодический интервал GPS на репитере (в часах) |

*(Алиас `gps advert [none|share|prefs]` см. в `advert.loc` в разделе 3.3.)*

---

### 3.9 Датчики и телеметрия (7 команд)

| Команда | Роли | Аргументы и диапазон | По умолч. | Ребут | Примечания |
|---|---|---|---|---|---|
| `sensors` *(алиас `telemetry`)* | `r, m` | — | — | Нет | Выводит АКБ (мВ), температуру МК и показания всех найденных I2C-датчиков (`AHTX0`, `BME280`, `BMP280`, `SHTC3`, `SHT4X`, `INA219`, `INA226`, `SHT3X`) |
| `sensor scan` | `r, m, c` | — | — | Нет | Повторный опрос 9 поддерживаемых I2C-чипов (вкл. `DS3231`) и сканирование `0x08..0x77` |
| `sensor list` | `r, m` | — | — | Нет | Список пользовательских I2C-дескрипторов (до 8) или `(none)` |
| `sensor add <desc>` | `r, m` | `<name> <addr> <reg> <type> <scale> <offset> <kind>` (≤95 симв.) | — | Нет | Добавить/заменить пользовательский I2C-датчик |
| `sensor del <name>` | `r, m` | имя дескриптора | — | Нет | Удалить пользовательский дескриптор (`OK` / `not found`) |
| `sensor get <key>` | `r, m` | `<key>` | — | Нет | Заглушка совместимости (`null`) |
| `sensor set <key> <val>` | `r, m` | `<key> <val>` | — | Нет | Заглушка совместимости (`can't find custom var`) |

---

### 3.10 Батарея и питание (11 команд)

| Команда / `get` / `set` (алиасы) | Роли | Аргументы и диапазон | По умолч. | Ребут | Требования / Примечания |
|---|---|---|---|---|---|
| `get adc.multiplier` / `set adc.multiplier <0\|k>` | `r, m, c` | `0` (по умолч. платы) или положительный коэф. делителя | `0` | Нет | **ADC** (все платы, кроме `xiao-c6`). См. [`docs/ADC_CALIBRATION.md`](ADC_CALIBRATION.md) |
| `get adc.multiplier.unit` | `r, m, c` | — | `default` | Нет | **Только ARM (nRF52840).** Возвращает `mV/LSB`, `divider` или `default` |
| `set adc.multiplier.lsb <val>` | `r, m, c` | `0` или положительное значение мВ/отсчёт | `default` | Нет | **Только ARM (nRF52840).** Калибровка в единицах `mV/LSB` |
| `get batt.cutoff` / `set batt.cutoff <val>` | `r, m, c` | `off`\|`0`, `default` (`3.00V`), или `2.70..3.40V` / `2700..3400mV` | `3.00V` | Нет | **ADC.** Порог защитного отключения при разряде (3 замера подряд; не выше текущего заряда и ≥`0.10V` ниже `batt.resume`) |
| `get batt.resume` / `set batt.resume <val>` | `r, m, c` | `off`\|`0` (полное выключение), `default` (`3.60V`), или `2.80..4.10V` / `2800..4100mV` | `3.60V` | Нет | **ADC.** Порог напряжения для выхода из сна разряда (≥`0.10V` выше `batt.cutoff`) |
| `get batt.sleep` / `set batt.sleep <val>` | `r, m, c` | `5..120` мин (допустимы суффиксы `m`, `min`) или `default` (`30`) | `30 min` | Нет | **ADC.** Интервал пробуждения для проверки АКБ во сне разряда |
| `power` | `r, m` | — | — | Нет | Выводит `batt:<mv> mV usb:n/a solar_chg:n/a ext:no charger:no` |
| `powersaving [on\|off\|stats]` | `r, m, c` | без арг. (статус) \| `on` \| `off` \| `stats` | `off` | Нет | Энергосбережение в простое и статистика сна |
| `cpu diag` | `u, c` | — | — | Нет | Диагностика авторазгона CPU ESP32-S3: текущая/базовая частота (`40/80/160 MHz`), глубина вложенности, число бустов и пиковый снимок регистров |
| `get pwrmgt.support` | `r, m` | — | `not supported` | Нет | Заглушка совместимости |
| `get pwrmgt.source` *(алиас `get pwrmgt.bootmv`)* | `r, m` | — | `not supported` | Нет | Заглушка совместимости |
| `get pwrmgt.bootreason` | `r, m` | — | `unknown` | Нет | Заглушка совместимости |

---

### 3.11 Статистика и журнал (7 команд)

| Команда | Роли | Аргументы | По умолч. | Ребут | Примечания |
|---|---|---|---|---|---|
| `stats` | `r, m` | — | — | Нет | Краткие счётчики: `rx=N tx=N fwd=N dup=N err=N` |
| `stats-core` | `u` | — | — | Нет | **Только USB Serial репитера.** JSON `{battery_mv, uptime_secs, errors, queue_len}` |
| `stats-radio` | `u` | — | — | Нет | **Только USB Serial репитера.** JSON `{noise_floor, last_rssi, last_snr, tx_air_secs, rx_air_secs}` |
| `stats-packets` | `u` | — | — | Нет | **Только USB Serial репитера.** JSON `{recv, sent, flood_tx, direct_tx, flood_rx, direct_rx, recv_errors, flood_expired}` |
| `clear stats` | `r, m, c` | — | — | Нет | Сбросить счётчики пакетов, ошибок и эфирного времени |
| `log` | `u, c` | — | — | Нет | Заглушка: `   EOF` (репитер Serial) / `> log unavailable` (компаньон) |
| `log start` / `log stop` / `log erase` | `r, m` | `start\|stop\|erase` | `stopped` | Нет | Управление флагом логирования репитера |

---

### 3.12 Дисплей, интерфейс и светодиод (7 команд)

| Команда / `get` / `set` (алиасы) | Роли | Аргументы и диапазон | По умолч. | Ребут | Требования / Примечания |
|---|---|---|---|---|---|
| `get screen` / `set screen <mode>` | `r, m, c` | `auto\|manual\|off` | `auto` | Нет | **Экран.** Политика сна дисплея. Также custom var `screen` |
| `get screen.timeout` / `set screen.timeout <secs>` | `r, m, c` | `5..300` с | `15` | Нет | **Экран.** Таймер автогашения в режиме `auto` |
| `get screen.home` / `set screen.home <page>` | `r, m, c` | Repeater: `home(0)\|nodes(1)\|stats(2)\|radio(3)\|power/sys(4)\|archive/spooler(5)`; Companion: `home(0)\|msgs/messages(1)\|nodes(2)\|radio(3)\|gps(4)\|ota(5)\|advert(6)` | `home` (0) | Нет | **Экран.** Стартовая страница после пробуждения |
| `get ui.show_clock` / `set ui.show_clock <0\|1\|on\|off>` | `c` | `0\|1\|on\|off` | `1` | Нет | **Экран.** Отображение часов в верхней строке компаньона |
| `screen [action]` *(алиас `ui`)* | `r, m, c` | без арг. (статус) \| `wake` \| `next` \| `prev` \| `clear` \| `page <N>` | — | Нет | **Экран.** Просмотр состояния экрана и удалённое перелистывание (на `xiao-c6` — `Error: no display UI`) |
| `get led` / `set led <on\|off\|1\|0>` | `r, m, c` | `on\|off\|1\|0` | `on` | Нет | **LED.** Общий выключатель встроенного светодиода. Также custom var `led` |
| `get buzzer` / `set buzzer <val>` | `r, m` | — | — | Нет | Заглушка на репитере (`Error: unsupported` / `no speaker`). На компаньоне используйте `alert.tone` (`alert.buzzer`) |

---

### 3.13 Звуковые и световые оповещения компаньона (10 команд — только Companion)

Подробная спецификация и схемы пайки для всех 10 плат: [`docs/alerts/README.md`](alerts/README.md) и [`docs/COMPANION_ALERTS_MCEP.md`](COMPANION_ALERTS_MCEP.md).

| Команда / `get` / `set` (алиасы) | Роли | Аргументы и диапазон | По умолч. | Ребут | Требования / Примечания |
|---|---|---|---|---|---|
| `alert` *(алиас `get alert`)* / `set alert <led> <tone> <pat> <quiet> [rem]` | `c` | полный профиль одной командой | `led:off tone:off pat:tiny quiet:off rem:15` | Нет | `MCEP alerts:1`. Чтение статуса (`out`, `saved`) и атомарная установка всего профиля |
| `alert help` *(алиас `alert ?`)* | `c` | — | — | Нет | Краткая справка по командам оповещений |
| `get alert.led` / `set alert.led <mode>` | `c` | `off(0)` \| `stock/onboard(1)` \| `ext/external(2)` | `off` | Нет | Режим `ext` требует `alert_ext_led:1` (отклоняется на `mesh-pocket` и `heltec-paper`) |
| `get alert.tone` / `set alert.tone <mode>` *(алиас `alert.buzzer`)* | `c` | `off(0)` \| `single(1)` \| `bridge(2)` | `off` | Нет | Требует `alert_piezo:1` (отклоняется на `heltec-paper`) |
| `get alert.pattern` / `set alert.pattern <pat>` | `c` | `tiny(0)` \| `two(1)` \| `three(2)` | `tiny` | Нет | Мелодия `Tiny` (3000→3367 Гц) либо 2 / 3 импульса по 100 мс |
| `get alert.quiet` / `set alert.quiet <range>` | `c` | `off\|none\|0` или `HH:MM-HH:MM` (также `HH:MM HH:MM`) | `off` | Нет | Тихие часы по локальному времени (`RTC + tz.offset`), поддерживают переход через полночь |
| `get alert.reminder` / `set alert.reminder <mins>` | `c` | `off` \| `0` (выкл) \| `1..1440` мин | `15` | Нет | Требует `alert_reminder:1` (платы с пьезо; отклоняется на `heltec-paper`) |
| `alert test [<led> <tone> <pat>]` *(алиас `alert preview`)* | `c` | без арг. (текущий профиль) или черновые параметры | — | Нет | Локальная проверка (игнорирует тихие часы) |
| `alert stop` | `c` | — | — | Нет | Немедленно остановить проигрываемое оповещение |
| `alert off` | `c` | — | — | Нет | Отключить LED и пьезо (сохраняя тихие часы и напоминание) |

---

### 3.14 Bluetooth LE и сопряжение (6 команд)

| Команда / `get` / `set` | Роли | Аргументы и диапазон | По умолч. | Ребут | Примечания |
|---|---|---|---|---|---|
| `get ble.enabled` / `set ble.enabled <on\|off\|1\|0>` | `r, m, c*` | `on\|off\|1\|0` | `off` (r), `on` (c) | Нет | На репитере работает на всех 10 платах. **На компаньоне** доступно только на Wi-Fi-платах (ESP32); на nRF52840 используйте `ble on` / `ble off` |
| `get ble.name` / `set ble.name [name]` | `r, m, c` | 0..24 симв. (без арг. — сброс на `MeshCore-<name>`) | по имени узла | Вручную | Пользовательское имя BLE-рекламы |
| `set pin <0\|100000..999999>` | `c` | `0` (случайный на каждое сопряжение) или `100000..999999` | `123456` или `0` (по плате) | Нет | Команды `get pin` нет (PIN виден в `ble status` и `CMD_DEVICE_QUERY`) |
| `ble on` / `ble off` / `ble status` | `u, c` | `on\|off\|status` | — | Нет | Оперативное управление BLE (на репитере: USB Serial и ESP32 BLE NUS, не LoRa) |
| `ble diag` | `u, c` | — | — | Нет | 4 hex-слова диагностики программного BLE-стека ESP32 (`MC_HAS_SW_BLE`) |
| `ble log` | `u` | — | — | Нет | **Только репитер ESP32 (`MC_HAS_SW_BLE`) по USB/BLE.** Кольцевой журнал событий BLE |

---

### 3.15 Wi-Fi (15 команд — платы ESP32 с `HW_CAP_WIFI`)

| Команда / `get` / `set` | Роли | Аргументы и диапазон | По умолч. | Ребут | Примечания |
|---|---|---|---|---|---|
| `get wifi.ssid` / `set wifi.ssid <ssid>` | `r, m, c` | 1..32 симв. | `""` | Авто (r) / Вручную (c) | SSID точки доступа Wi-Fi |
| `get wifi.pwd` / `set wifi.pwd [pwd]` | `r, m, c` | без арг. (очистить) или 8..63 симв. | `""` | Авто (r) / Вручную (c) | **Асимметрия:** `get wifi.pwd` существует **только на Companion по USB Serial** (отклоняется по BLE/LoRa); на репитере `get wifi.pwd` нет |
| `set wifi.clear` | `r, m, c` | — | — | Авто (r) / Вручную (c) | Очистить сохранённые SSID и пароль Wi-Fi |
| `get wifi.enabled` / `set wifi.enabled <on\|off\|1\|0>` | `r, m, c` | `on\|off\|1\|0` | `on` | Авто (r) / Вручную (c) | На Companion `0`/`off` также немедленно останавливает Wi-Fi |
| `get wifi.ps` / `set wifi.ps <on\|off\|1\|0>` | `r, m, c` | `on\|off\|1\|0` | `on` | Нет | Сохранённый режим `Modem-Sleep` (применяется сразу) |
| `get wifi.tcp` / `set wifi.tcp <on\|off\|1\|0>` | `c` | `on\|off\|1\|0` | `off` | Нет | Только Companion: открыть полный протокол Companion по TCP `:5000` в доверенной LAN (сохраняется во flash, применяется сразу; при `off` доступны только `DEVICE_QUERY`, `MCEP_INFO`/`SCREEN` и OTA по `fw tcp`) |
| `get wifi.status` | `r, m, c` | — | — | Нет | Краткий статус подключения Wi-Fi, IP и RSSI |
| `get wifi.ip` | `c` | — | — | Нет | Только Companion: текущий IPv4-адрес или `none` |
| `wifi status` | `r, m, c` | — | — | Нет | Подробный runtime-статус 802.11 / DHCP / IP / MQTT / TimeFetch |
| `wifi sta <ssid> [pwd]` | `r, m, c` | `<ssid> [pwd]` | — | Нет | Немедленное временное подключение STA (не сохраняется во flash) |
| `wifi stop` | `r, m, c` | — | — | Нет | Немедленно остановить Wi-Fi STA / AP / ESP-NOW |
| `wifi ps <0\|1>` | `r, m, c` | `0\|1` | — | Нет | Временное переключение Wi-Fi Power-Save (не сохраняется) |
| `wifi diag` | `r, m, c` | — | — | Нет | Низкоуровневые счётчики MAC/PHY Wi-Fi |
| `wifi rate <1\|6>` | `r, m, c` | `1` (1 Мбит/с 802.11b) \| `6` (6 Мбит/с OFDM) | `1` | Нет | Скорость передачи 802.11 TX |
| `wifi espnow` | `r, m` | — | — | Нет | Только репитер (явно заблокировано на компаньоне). Запуск ESP-NOW |

---

### 3.16 Мост (Bridge — 7 команд, Repeater / Room Server)

| Команда / `get` / `set` | Роли | Аргументы и диапазон | По умолч. | Ребут | Примечания |
|---|---|---|---|---|---|
| `get bridge.type` | `r, m` | — | `espnow` (ESP32) / `serial` (nRF) | Нет | Только чтение |
| `get bridge.enabled` / `set bridge.enabled <on\|off>` | `r, m` | `on\|off` | `off` | Нет | Включение моста *(Примечание: `powersave.c` также принимает точное `set bridge.enabled on\|off` на компаньоне для флага бодрствования)* |
| `get bridge.delay` / `set bridge.delay <0..10000>` | `r, m` | `0..10000` мс | `500` | Нет | Задержка пересылки через мост |
| `get bridge.source` / `set bridge.source <src>` | `r, m` | `rx` \| `logRx` \| `logrx` vs `tx` | `tx` | Нет | Выбор источника пакетов для моста |
| `get bridge.channel` / `set bridge.channel <1..14>` | `r, m` | `1..14` | `1` | Нет | Канал Wi-Fi для ESP-NOW |
| `get bridge.secret` / `set bridge.secret <secret>` | `r, m` | 1..31 симв. | `LVSITANOS` | Нет | Общий секрет ESP-NOW моста |
| `get bridge.baud` / `set bridge.baud <baud>` | `r, m` | `9600..115200` | `115200` | Нет | Скорость UART для последовательного моста |

---

### 3.17 MQTT-аплинк (12 команд — репитеры ESP32 с `HW_CAP_WIFI`)

> **Обратите внимание на асимметрию имён `mqtt.status`:**
> - `get mqtt.status` — **живой статус подключения** к брокерам;
> - `get mqtt.statuscfg` — **сохранённая настройка** публикации статуса (`on`/`off`), изменяемая командой `set mqtt.status on|off`;
> - `send mqtt.status` (или `mqtt.status`) — **немедленная публикация** статуса.

| Команда / `get` / `set` (алиасы) | Роли | Аргументы и диапазон | По умолч. | Ребут | Примечания |
|---|---|---|---|---|---|
| `get mqtt.status` | `r, m` | — | — | Нет | Живое состояние соединений MQTT и счётчики публикаций |
| `get mqtt.statuscfg` / `set mqtt.status <on\|off>` | `r, m` | `on\|off` | `on` | Нет | Включение периодической публикации JSON-статуса |
| `send mqtt.status` *(алиас `mqtt.status`)* | `r, m` | — | — | Нет | Поставить немедленную публикацию статуса в очередь |
| `get mqtt.iata` / `set mqtt.iata [code]` | `r, m` | до 3 букв/цифр (верхний регистр) или пусто → `UNSET` | `UNSET` | Авто | Код региона/аэропорта в топике MQTT |
| `get mqtt.packets` / `set mqtt.packets <on\|off>` | `r, m` | `on\|off` | `on` | Нет | Публикация принятых пакетов |
| `get mqtt.tx` / `set mqtt.tx <on\|off>` | `r, m` | `on\|off` | `on` | Нет | Включать исходящие/ретранслируемые пакеты |
| `get mqtt.raw` / `set mqtt.raw <on\|off>` | `r, m` | `on\|off` | `off` | Нет | Публикация сырых hex-кадров |
| `get mqtt.owner` / `set mqtt.owner [64-hex]` | `r, m` | 64 hex-симв. (pubkey владельца) или пусто (очистить) | `""` | Авто | Публичный ключ владельца в JWT и статусе |
| `get mqtt.email` / `set mqtt.email [email]` | `r, m` | 0..47 симв. (пусто — очистить) | `""` | Авто | Email владельца в статусе |
| `get mqtt.client_version` | `r, m` | — | `ommesh-fw <N>` | Нет | Возвращает `> ommesh-fw <N>` |
| `get mqtt.ommesh` / `set mqtt.ommesh <on\|off>` | `r, m` | `on\|off` | `on` | Авто | Брокер Ommesh |
| `get mqtt.meshcoretel` / `set mqtt.meshcoretel <on\|off>` | `r, m` | `on\|off` | `off` | Авто | Брокер MeshCore Telemetry |

---

### 3.18 Обновления прошивки и OTA (21 команда)

| Команда / `get` / `set` (алиасы) | Роли | Аргументы и диапазон | По умолч. | Ребут | Требования / Примечания |
|---|---|---|---|---|---|
| `fw` | `r, m, c` | — | — | Нет | Текущая версия, состояние загрузчика обновлений, пробного запуска и отката |
| `fw info` | `r, m, c` | — | — | Нет | Плата/роль, слот, откат, канал, авторежим, корни, источник Wi-Fi/LoRa, раздача (по Serial — статус и кэш) |
| `fw help` *(алиас `fw ?`)* | `r, m, c` | — | — | Нет | Краткая справка по OTA с учётом роли и наличия Wi-Fi |
| `fw check` | `r, m, c` | — | — | Нет | Проверить и скачать подписанное обновление без перезагрузки (нужен `fw.root`) |
| `fw update` | `r, m, c` | — | — | Авто | Проверить, скачать, установить и перезагрузить, если есть новая версия (нужен `fw.root`) |
| `fw install` | `r, m, c` | — | — | Авто | Установить уже скачанный образ (пауза 1.5 с для отправки ответа; ждёт окончания раздачи соседям) |
| `fw cancel` | `r, m, c` | — | — | Нет | Отменить текущую загрузку или подготовленное обновление (`fw.auto` не меняется) |
| `fw rollback` | `r, m, c` | — | — | Авто | **Только ESP32-S3, ESP32-C6 и T-Echo (`HW_CAP_OTA_ROLLBACK`).** Откат на предыдущий слот |
| `fw confirm` | `u` | — | — | Нет | **Только USB Serial репитера.** Явное подтверждение пробного запуска |
| `fw ble` *(алиасы `start ota ble`, `start ota` без Wi-Fi, `ble` на nRF USB)* | `r, m` | — | — | Нет | Открыть временное окно BLE OTA с PIN (`ble_ota`) |
| `fw ble open` | `r, m` | — | — | Нет | Открыть окно BLE OTA **без PIN** (`ble_ota`) |
| `fw ble stop` | `u` | — | — | Нет | **Только репитер ESP32 (`MC_HAS_SW_BLE`) по USB/BLE.** Закрыть окно BLE OTA |
| `fw wifi` *(алиасы `start ota`, `start ota wifi` на Wi-Fi)* | `r, m` | — | — | Нет | **Wi-Fi.** Поднять временную AP `MeshCore-OTA-xxxx` со случайным паролем и 6-значным HTTP-кодом `/update?code=...` |
| `fw tcp` | `r, m, c` | — | — | Нет | **Wi-Fi.** Открыть 15-минутное окно OTA по TCP `:5000` поверх текущего STA |
| `get fw.root` / `set fw.root <off\|64-hex[,64-hex]>` | `r, m, c` | `off` или 1..4 отпечатка SHA-256 Ed25519 | вшит `nw.ommesh.ru` | Нет | **Запись и сброс только через физический Serial. Ответ OK после сохранения во Flash.** |
| `get fw.owner` / `set fw.owner <off\|64-hex[,64-hex]>` | `r, m, c` | `off` или 1..4 отпечатка со-подписанта | `off` | Нет | **Запись и сброс только через физический Serial. Ответ OK после сохранения во Flash.** |
| `get fw.auto` / `set fw.auto <mode>` | `r, m, c` | `off\|download\|install` | `off` | Нет | Политика фонового обновления |
| `get fw.channel` / `set fw.channel <ch>` | `r, m, c` | `stable\|dev` | `stable` | Нет | Канал релизов (`S<N>` vs `D<N>`) |
| `get fw.source` / `set fw.source <src>` | `r, m, c` | `auto` или имя/hex-префикс LoRa-репитера (1..31 симв.) | `auto` | Нет | Привязка к конкретному LoRa-соседу (обходит локальный Wi-Fi FwStore) |
| `get fw.serve` / `set fw.serve <on\|off>` | `r, m` | `on\|off` | `off` | Нет | Кэширование и раздача прошивок LoRa-соседям (`FW_QUERY`/`FW_GET`) |
| `get fw.server` / `set fw.server <host[:port]>` | `r, m, c` | 1..63 симв. `host[:port]` | `nw.ommesh.ru` | Нет | **Wi-Fi.** HTTP-сервер каталога и образов прошивок |

---

### 3.19 Офлайн-архив сообщений — Spooler / MCSP v2.3 (8 команд — репитеры ESP32)

Подробная спецификация: [`docs/RFC_OFFLINE_CATCHUP.md`](RFC_OFFLINE_CATCHUP.md). На компаньоне команд `catchup` в CLI нет — синхронизация идёт через бинарный прокси `MCEP_SUB_MCSP (0x70 0x0B)`.

| Команда / `get` / `set` | Роли | Аргументы и диапазон | По умолч. | Ребут | Примечания |
|---|---|---|---|---|---|
| `get spooler` / `set spooler <arg>` | `r, m` | `on` \| `off` \| `mode public` \| `mode acl` | `off (acl)` | Нет | Включение архива (`set spooler on` требует отформатированный раздел — при `needs_format` сначала выполните `spooler format`) |
| `spooler format` | `r, m` | — | — | Нет | Первичное форматирование выделенного раздела NOR Flash под архив |
| `spooler stats` | `r, m` | — | — | Нет | `> en=<0\|1> mode=<pub\|acl> ep=<эпоха> dm=<N> grp=<N> srv=<N> ttl=<ч> fill=<%> nf=<0\|1> ts=<0\|1>` |
| `spooler clear` | `r, m` | — | — | Нет | Очистить архив и увеличить `epoch_id` |
| `spooler acl list` | `r, m` | — | — | Нет | Число и 6-байтные префиксы ключей клиентов в `spooler_acl` |
| `spooler acl add <64-hex>` | `r, m` | 64 hex-симв. (полный 32 Б pubkey клиента) | — | Нет | Выдать клиенту read-only доступ к архиву |
| `spooler acl del <64-hex>` | `r, m` | 64 hex-симв. (полный 32 Б pubkey клиента) | — | Нет | Отозвать доступ клиента |
| `spooler ttl <hours>` | `r, m` | `1..720` ч | `72` | Нет | Логический срок хранения/выдачи сообщений в часах |

---

### 3.20 Проводная диагностика Serial (`$OMMESH,*` — 6 команд)

Отправляются обычной текстовой строкой, начинающейся с `$` + перевод строки, **только по физическому проводу USB/UART** (работают и на Repeater, и на Companion; по радио не принимаются).

| Команда | Роли | Платформа | Назначение |
|---|---|---|---|
| `$OMMESH,FAULT` | `u, c` | Все 3 ISA | Вывести последнюю сохранённую в RAM запись о сбое CPU |
| `$OMMESH,CLEARFAULT` | `u, c` | Все 3 ISA | Очистить запись о сбое CPU |
| `$OMMESH,RECOVERY` | `u, c` | ESP32-S3 (Xtensa) | Счётчики восстановления BLE/радио |
| `$OMMESH,LLCP` | `u, c` | ESP32-S3 (Xtensa) | Состояние BLE LLCP |
| `$OMMESH,COEX` | `u, c` | ESP32-S3 (Xtensa) | Интервал BLE, очередь Wi-Fi, предоставленные окна радио и состояние таймера ROM |
| `$OMMESH,BLEERR` | `u, c` | ESP32-S3 (Xtensa) | Счётчики ошибок BLE-контроллера |

#### Как проверить одновременную работу Wi-Fi и BLE на Heltec V4

После `$OMMESH,COEX` плата возвращает `[COEX]` и 11 чисел по 32 бита в шестнадцатеричном виде. Первые семь полей совпадают с предыдущим форматом. Время и счётчики отсчитываются от загрузки платы.

| Слово | Значение |
|---|---|
| 1 | Время работы в мс |
| 2 | Интервал соединения BLE в целых мс, 0 при отсутствии данных |
| 3 | Текущая длина очереди передачи Wi-Fi, от 0 до 12 |
| 4 | Всего кадров Wi-Fi, принятых в очередь для отложенной передачи |
| 5 | Сколько кадров не поместилось в очередь |
| 6 | Сколько раз планировщик прервал занятую передачу Wi-Fi, чтобы отдать радио BLE |
| 7 | Сколько раз контроллер BLE сам перезапустился из-за зависшего события |
| 8 | Сколько окон Wi-Fi прошло проверку записи и запуска аппаратного таймера |
| 9 | Сколько из них получили повышенный приоритет |
| 10 | Сколько из приоритетных окон выдано в ожидании маяка своей точки доступа |
| 11 | Если 1, запись или запуск таймера не подтвердились и до перезагрузки действует программное расписание |

При одновременной работе Wi-Fi и BLE восьмой счётчик должен расти. Нулевое десятое поле допустимо. Например, точка доступа могла ещё не прислать подходящий маяк. Число выданных окон показывает работу арбитра. Успешность приёма измеряется отдельно. [Описание алгоритма и проверка без платы](ESP32S3_COEX.md).

Рост четвёртого счётчика во время работы BLE ожидаем. При обрыве сравните пятое, шестое и седьмое слова до и после сбоя. Прерывание передачи ещё не означает потерю данных на уровне TCP. Седьмое слово дополняет счётчик перезапусков из `$OMMESH,RECOVERY`.

Для проверки соединений подключите USB, освободите порт и замените `COM27` на свой порт. Скрипту нужны Python 3.9+ и `pyserial`. Для проверки Wi-Fi дождитесь выдачи IP и подключите компьютер к той же сети. Для пассивной проверки BLE подключите телефон заранее и пользуйтесь приложением во время теста. Выберите одну команду для текущего режима платы.

```sh
python tools/stress_ble_wifi.py --port COM27 --role companion --duration 600 --json-out coex.json
python tools/stress_ble_wifi.py --port COM27 --role repeater --only-wifi --duration 600 --json-out wifi.json
python tools/stress_ble_wifi.py --port COM27 --role companion --only-ble --duration 600 --json-out ble.json
```

Флаги `--only-wifi` и `--only-ble` определяют нагрузку и проверяемые счётчики. Радиоинтерфейсы на плате настраиваются отдельно. Скрипт проверяет Wi-Fi через системный `ping`, для Companion также отправляет `DEVICE_QUERY` на TCP-порт 5000. Если этот сервис выключен, добавьте `--no-tcp`. Опция `--no-ping` отключает ICMP. Для активной проверки BLE вместо телефона установите `bleak` и добавьте `--ble "имя устройства"`. Скрипт не открывает окно записи OTA.

Для сравнения версий сохраните отдельные отчёты при одинаковом расстоянии до роутера и нагрузке. Код выхода 0 означает `PASS`, 1 — `FAIL`, 2 — недостаточно телеметрии (`INCONCLUSIVE`) или неверные аргументы. Смотрите `errors`, `samples` и число ответов. На старых сборках без `$OMMESH,COEX` соответствующие поля равны `-1`. При плановом отключении AP или телефона обрыв ожидаем, поэтому восстановление проверяйте отдельным прогоном.

---

## 4. Пользовательские переменные Companion (`CMD_GET_CUSTOM_VARS` / `CMD_SET_CUSTOM_VAR`)

Доступны приложениям по бинарному протоколу компаньона (`CMD_GET_CUSTOM_VARS = 40`, `CMD_SET_CUSTOM_VAR = 41`, по USB и BLE):

| Ключ | Значения `GET` | Допустимые значения `SET` | По умолч. | Назначение |
|---|---|---|---|---|
| `gps` | `0\|1` | `0\|1\|on\|off` | `1` | Включение/выключение GPS компаньона |
| `screen` | `auto\|manual\|off` | `auto\|manual\|off\|on\|1\|0` | `auto` | Режим автогашения экрана (по префиксу: `a`/`1`/`on`, `m`, `0`/`of`) |
| `led` | `0\|1` | `0\|1\|on\|off` | `1` | Общий выключатель встроенного светодиода |
| `flood_guard` | `0\|1` | `0\|1\|on\|off` | `0` | Защита от флуда (зеркало CLI `get/set flood.guard`) |
| `time_sync` | `off\|listen\|auto` | `off\|0\|listen\|1\|auto\|2\|now` | `listen` | Режим TimeSync; значение `now` немедленно отправляет запрос `ANON_REQ` (как `time sync`) |

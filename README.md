<div align="center">

<img src="docs/images/hero-banner.jpg" alt="ommesh-fw — Bare-Metal C + Assembly Firmware for Ommesh" width="100%" />

<br />

# 🦊 ommesh-fw — Bare-Metal прошивка Ommesh на Freestanding C и ассемблере

**Полная bare-metal прошивка с поддержкой протокола [MeshCore](https://github.com/meshcore-dev/MeshCore) и расширений **MCEP v4**, сочетающая единое ядро на freestanding C (без `libc` и динамической кучи) с рукописным ассемблером для криптографии, HAL и бесблобовых радиоконтроллеров сразу под 3 процессорные архитектуры (`ARM Thumb-2`, `RISC-V RV32`, `Xtensa LX7`).**

> Версии `ommesh-fw` нумеруются последовательно (`1`, `2`, `3`, …) с сохранением обратной совместимости по протоколу. Сопоставление версий с коммитами поддержки протокола и справочник CLI-команд публикуются на **[fw.ommesh.ru](https://fw.ommesh.ru)** ([команды консоли](https://fw.ommesh.ru/commands), локально — [`docs/CLI_COMMANDS.md`](docs/CLI_COMMANDS.md) и [`compat.json`](compat.json)).

[![Architecture: Freestanding C + ASM](https://img.shields.io/badge/Architecture-Freestanding_C_%2B_ASM-00d8ff?style=for-the-badge)](#архитектура-и-структура-исходников)
[![Zero SDK / Zero Blobs / Zero Heap](https://img.shields.io/badge/SDK_%2F_Blobs_%2F_Heap-Zero_(No_libc)-ff5f56?style=for-the-badge)](#архитектура-и-структура-исходников)
[![Architectures](https://img.shields.io/badge/ISAs-ARM_Thumb--2_%7C_RISC--V_RV32_%7C_Xtensa_LX7-2ecc71?style=for-the-badge)](#-три-процессорные-архитектуры--единое-c-ядро-и-нативный-asm)
[![QEMU Verified](https://img.shields.io/badge/QEMU-All_Suites_PASS-f39c12?style=for-the-badge)](#сборка-и-проверка)
[![Silicon & RF Tested](https://img.shields.io/badge/Live_868_MHz_RF-Verified_on_Silicon-9b59b6?style=for-the-badge)](#-проверено-на-живом-железе-и-в-реальном-эфире)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue?style=for-the-badge)](LICENSE)

*Freestanding C (`-ffreestanding -nostdlib`) + чистый ассемблер (`crypto`, `HAL`, 2.4 ГГц радио) • 3 архитектуры • 12 плат • Zero-Blob Wi-Fi/BLE • в **2–5.4 раза компактнее** MeshCore C++ (Stock SDK)*

</div>

---

## ✨ Зачем и что это такое?

**ommesh-fw** — это бескомпромиссная bare-metal прошивка для экосистемы [Ommesh](https://ommesh.ru), полностью совместимая по радиоэфиру, отказоустойчивому хранилищу настроек (`MCRS`/`MCLG`) и USB/BLE-протоколу с сетью [MeshCore](https://github.com/meshcore-dev/MeshCore) и расширениями **MCEP v4**, построенная **без SDK, RTOS, стандартной библиотеки C и бинарных радио-блобов ESP-IDF**:

- **Гибрид лучшего из двух миров — Freestanding C + ручной ассемблер:**
  - Вся **криптография** (`SHA-256/512`, `AES-128`, `Ed25519`/`X25519`, константный по времени `NIST P-256`), **стартап**, прямое управление регистрами периферии (`USBD`, `SPIM` EasyDMA, `TWIM`, `SAADC`/eFuse `ADC`, `TSENS`/`TEMP`, `NVMC`, `QSPI`, `RNG`, `RTC`, `WDT`, `SSD1306`, `ST7735`, `ST7789`, `ILI9342C`, `SSD1680/1681/1682`), `SoftDevice S140`, бесблобовые контроллеры **Wi-Fi WMAC DMA** и **BLE 5.0/5.3 Mask ROM LL**, а также автономные OTA-установщики написаны вручную на **чистом ассемблере** под каждую из трёх архитектур.
  - Вся общая логика протокола, сетевой стек `802.11`/`WPA2`/`TCP/IP`/`MQTT`, хост-стек `BLE LESC`, потоковая дельта-OTA, хранилище `MCRS`/`MCLG`, драйверы радио (`SX1262`/`LR2021`) и 9 I2C-сенсоров, русский UI и приложения вынесены в **единую кросс-архитектурную кодовую базу на freestanding C** (`-ffreestanding -nostdlib -fno-builtin -Oz/-Os`) без `libc`, `malloc` и кучи — только статические таблицы фиксированного размера в SRAM.
- **В 2.1–5.4 раза компактнее MeshCore C++ (Stock SDK) при полном наборе функций:** отсутствие тяжёлых SDK, RTOS и бинарных радио-блобов удерживает размер готовых прошивок в пределах **167–180 КБ** на nRF52840, **~211 КБ** на ESP32 и **299–321 КБ** на ESP32-C6 / ESP32-S3 (включая бесблобовый Wi-Fi, BLE 5.0, MQTT, Spooler и дельта-OTA), а автономные ASM-установщики занимают всего **2.2–2.6 КБ**.
- **Сохранность профиля и бесшовное обновление (по USB, BLE, Wi-Fi и LoRa OTA):** узел хранит настройки и ключи в отказоустойчивых NOR-разделах (`MCRS` для `Identity`/`Prefs`/`Channels`/`Clock`, `MCUI v2`, `MCRS-LNT` и журнал контактов `MCLG`), поддерживает миграцию ключей из `LittleFS v1` (MeshCore C++) и при обновлении мгновенно выходит в эфир со старым ключом, именем, частотой и всеми каналами (подробный регламент обновлений — в [`docs/OTA_MIGRATION_PLAN.md`](docs/OTA_MIGRATION_PLAN.md)).
- **Полный паритет консольного API и протокола ([`compat.json`](compat.json), [`docs/CLI_COMMANDS.md`](docs/CLI_COMMANDS.md), [fw.ommesh.ru/commands](https://fw.ommesh.ru/commands)):** перенесены консольные команды и ключевые возможности `MeshCore C++` (read-only пароль и сохранённый `ACL`, подписки на телеметрию, периодический GPS и `GpsGuard`, RTC guard, `advert.loc`, `adc.multiplier`, `ble.name`, дробный `tz.offset`, `Scope 0`, фильтрация LoRa без CRC) и расширения **ommesh-fw / MCEP v4** (хранилище `MCRS`/`MCLG`, потоковая дельта-OTA, `TimeServe`, `BLE LESC`, звуковые и световые оповещения компаньона, офлайн-архив `MCSP v2.3` Spooler, защита АКБ `batt.cutoff`/`batt.resume`/`batt.sleep`, настройки экрана `screen.timeout`/`screen.home`, внутренняя температура МК в `CayenneLPP`).

<div align="center">
  <img src="docs/images/size-comparison.jpg" alt="Firmware Size Comparison — ommesh-fw up to 5.4x smaller than MeshCore C++ (Stock SDK)" width="100%" />
</div>

---

## 🧩 Три процессорные архитектуры — единое C-ядро и нативный ASM

<div align="center">
  <img src="docs/images/mascot-tri-isa.jpg" alt="Shared Freestanding C Core over ARM Thumb-2 • RISC-V RV32 • Xtensa LX7/LX6 Assembly" width="92%" />
</div>

Единая кросс-архитектурная логика из `src/` и общие константы (`include/*_consts.inc`, `src/include/`) компилируются напрямую поверх нативных ассемблерных слоёв криптографии, HAL и 2.4 ГГц радио для трёх разных систем команд, обеспечивая побитовую идентичность поведения в эфире:

| Архитектура | Целевые МК | Компилятор / ABI | Трансиверы и 2.4 ГГц (ASM HAL) | Платы (12 шт.) |
|---|---|---|---|---|
| **ARM Cortex-M4F** (`Thumb-2`) | Nordic **nRF52840** | `clang --target=thumbv7em-none-eabihf` (`-Oz`, AAPCS) | Semtech `SX1262` (+ FEM `KCT8103L`) • `SoftDevice S140 BLE` | `ProMicro (Faketec)`, `LilyGO T-Echo`, `Heltec T114`, `Heltec T096`, `Heltec Mesh Pocket` |
| **RISC-V** (`RV32IMAC`) | Espressif **ESP32-C6** | `clang --target=riscv32-unknown-none-elf` (`-Oz`, `ilp32`) | Semtech `LR2021` • **Zero-Blob Wi-Fi** (Mask ROM PHY + WMAC DMA) | `Seeed XIAO ESP32-C6 + Core2021-HF` |
| **Xtensa** (`LX7` / `LX6`) | Espressif **ESP32-S3** / **ESP32** | `xtensa-esp32s3-elf-gcc` / `xtensa-esp32-elf-gcc` (`-Os`, `call8` Windowed ABI\*) | Semtech `SX1262` (+ FEM `GC1109`/`KCT8103L`/`E22`) • **Zero-Blob Wi-Fi + BLE 5.0** | `Heltec V4`, `Heltec V4 R8`, `Heltec V3`, `Heltec Wireless Paper`, `LilyGo T3-S3`, `M5Stack Core + E22` |

> *\*На Xtensa LX7 вся ассемблерная криптография `Curve25519` / `P-256` и деления (`xt_div.S`) реализованы строго без опкодов `muluh`/`mulsh`/`quou`/`remu` (что автоматически проверяется дизассемблером при сборке), гарантируя 100% совместимость как с реальным кремнием ESP32-S3, так и с `qemu-xtensa -cpu dc232b`.*

---

## ✅ Матрица возможностей (`ommesh-fw`)

Сводная карта того, что реализовано в проекте на текущий момент по всем трём процессорным архитектурам:

| Подсистема / Возможность | Слой реализации | ARM Cortex-M4F (`nRF52840`) | RISC-V RV32 (`ESP32-C6`) | Xtensa LX7/LX6 (`ESP32-S3 / ESP32`) |
|---|---|:---:|:---:|:---:|
| **Криптография** (`SHA-256/512`, `HMAC`, `AES-128`, `Ed25519`, `X25519` + кеш, `NIST P-256`) | **Pure ASM** | ✅ | ✅ | ✅ |
| **LoRa-радио** (`CAD`, динамический `CR`, фильтрация без CRC, FEM) | **C + ASM SPI** | ✅ `SX1262` + FEM | ✅ `LR2021` | ✅ `SX1262` + FEM |
| **Роли узла** (`Repeater`, `Room Server`, `Companion v14` + `MCEP v4`) | **Freestanding C** | ✅ | ✅ | ✅ |
| **Консоль и удалённый админ** (полный паритет CLI MeshCore v1.19+ и `ommesh-fw`, `ro.password`, `ACL`, [справочник](docs/CLI_COMMANDS.md)) | **Freestanding C** | ✅ | ✅ | ✅ |
| **Хост-стек BLE LESC** (`ATT/GATT NUS`, `SMP Passkey` 20 раундов, `P-256`, `RPA/IRK`) | **C + ASM `p256`/`aes`** | ✅ | ✅ | ✅ |
| **Нативный радиоконтроллер BLE на железе** | **Pure ASM** | ✅ `SoftDevice S140` | ⏳ *(хост готов, ASM BLE 5.3 LL в работе)* | ✅ **Pure-ASM BLE 5.0** *(0 блобов, TDM с Wi-Fi)* |
| **Бесблобовый Wi-Fi 802.11** (STA/AP, `WPA2-PSK`, `ARP`/`IPv4`/`UDP`/`DHCP`/`DNS`/`TCP`) | **ASM WMAC + C стек** | ➖ *(нет Wi-Fi в SoC)* | ✅ **Zero-Blob WMAC** | ✅ **Zero-Blob WMAC** |
| **Сетевые службы** (`MQTT` uplink с TCP ARQ, `WebSocket/JWT`, `ESP-NOW` бридж) | **Freestanding C** | ➖ *(нет Wi-Fi в SoC)* | ✅ | ✅ |
| **Синхронизация времени** (`TimeSync` по эфиру + шлюз `TimeServe` + `TimeFetch`) | **Freestanding C** | ✅ `TimeSync` + `TimeServe` | ✅ `TimeSync` + `TimeServe` + `TimeFetch` | ✅ `TimeSync` + `TimeServe` + `TimeFetch` |
| **Потоковая дельта-OTA** (`zlib` + `bsdiff40`, `Ed25519 MCFW`, `MCIP`, автооткат) | **C + ASM установщики** | ✅ USB / BLE / LoRa + установщики | ✅ USB / LoRa / Wi-Fi TCP | ✅ USB / BLE / LoRa / Wi-Fi TCP |
| **Отказоустойчивое хранилище** (`MCRS`/`MCLG`, `MCUI v2`, `MCRS-LNT`, миграция `LittleFS`) | **C + ASM Flash/QSPI** | ✅ + внешняя `QSPI` (T-Echo) | ✅ | ✅ |
| **Русский UI и экраны** (автосон, `2×` шрифты, экраны `OTA` и `BLE PIN`) | **C + ASM Display HAL** | ✅ OLED / TFT / E-Paper | ➖ *(headless плата)* | ✅ OLED / E-Paper / TFT |
| **Звук и свет компаньона** (`Tiny` пьезо «Один пин»/«Мост`, внешний/встроенный LED, тихие часы, оффлайн-напоминание, [схемы подключения](docs/alerts/README.md)) | **C + Hardware PWM/LEDC** | ✅ `PWM1/PWM2` EasyDMA | ✅ `LEDC` 40 МГц XTAL | ✅ `LEDC` 40 МГц XTAL |
| **Офлайн-архив сообщений (`MCSP v2.3` / Spooler)** (репитер-спулер в NOR Flash + прокси компаньона `MCEP 0x0B`, [RFC](docs/RFC_OFFLINE_CATCHUP.md)) | **Freestanding C + Flash** | ✅ прокси компаньона | ✅ Spooler + прокси | ✅ Spooler + прокси |
| **GPS и телеметрия** (когерентный `NMEA`, `GpsGuard`, 9 I2C-чипов `CayenneLPP`, `ADC`, `TSENS/TEMP`) | **C + ASM I2C/ADC** | ✅ | ✅ | ✅ |
| **Энергосбережение и защита АКБ** (`WFI`/`waiti`, `Modem-Sleep`, `batt.cutoff`/`batt.resume`/`batt.sleep`, `screen.timeout`/`screen.home`) | **C + ASM Clock/PM** | ✅ `WFI` + автосон экрана | ✅ `waiti` + `Modem-Sleep` | ✅ `waiti` + `Deep Modem-Sleep` + автосон |
| **Хост-консоль** (Serial / автосброс в загрузчик) | **Pure ASM HAL** | ✅ USB CDC-ACM (`USBD`) | ✅ USB-Serial/JTAG | ✅ USB-Serial/JTAG / UART0 |
| **Автоматическая верификация в QEMU** (11 кросс-архитектурных сюитов × 3 ISA) | **QEMU CI** | ✅ PASS | ✅ PASS | ✅ PASS |

*Обозначения: ✅ — реализовано и протестировано • ⏳ — протокольная часть и заготовка ASM LL готовы, доводка радиоконтроллера в работе • ➖ — аппаратно отсутствует на платформе.*

---

## 🛡️ Рукописная ASM-криптография, бесблобовый Wi-Fi/BLE и дельта-OTA

<div align="center">
  <img src="docs/images/mascot-crypto-ota.jpg" alt="Hand-Written Assembly Cryptography & Streaming Delta-OTA" width="92%" />
</div>

### 🔐 Криптографическое ядро на чистом ассемблере (`arch/*/crypto/`, `arch/*/ble/p256.S`)
- **Симметричное шифрование эфира:** `AES-128-ECB` (единый `S-box` на LoRa, BLE и Wi-Fi без дублирования ПЗУ) + усечённый 2-байтный `HMAC-SHA256` (`Encrypt-then-MAC` / `MAC-then-Decrypt`), `SHA-256` и `SHA-512` (FIPS 180-4 / RFC 2104) — полностью на ручном ассемблере для ARM, RV32 и Xtensa.
- **Идентичность и ключи MeshCore:** `Ed25519` в расширенном формате `orlp/ed25519` (совместимая генерация ключей, подпись и верификация `ADVERT` и `MCFW`-релизов) + конвертация точек Эдвардса в Монтгомери и лестница Монтгомери `X25519` с кешированием общих секретов для личных сообщений (`TXT_MSG`), `ANON_REQ` и `PATH`.
- **Стек Bluetooth LE Secure Connections (`arch/*/ble/p256.S` + `src/ble/`):** константное по времени ассемблерное скалярное умножение на кривой **NIST P-256** (с отсевом внекривых точек и `DEBUG_PUBLIC_KEY`) + единый хост-стек на freestanding C (`AES-CMAC`, `f4`, `f5`, `f6`, `g2`, `ah`, сервис **Nordic UART ATT/GATT**, 20-раундовый `SMP Passkey` пейринг, хранилище на 4 бонда с разрешением `RPA` по `IRK` и экспоненциальный локаут).
  - На **nRF52840** работает поверх `SoftDevice S140` (`arch/arm/hal/softdevice_svc.S`).
  - На **ESP32-S3** работает собственный **нативный ассемблерный BLE 5.0 контроллер** (`arch/xtensa/hal/ble_s3.S`), напрямую управляющий Mask ROM Link Layer с одновременным TDM-сосуществованием Wi-Fi и BLE — без единого бинарного `.a`-блоба Espressif.

### 🌐 Zero-Blob Wi-Fi 802.11, WPA2-PSK, TCP/IP и MQTT (`arch/*/hal/wifi_*.S` + `src/net/`)
- **Ноль бинарных блобов ESP-IDF:** прямые ассемблерные драйверы `wifi_s3.S` (ESP32-S3) и `wifi_c6.S` (ESP32-C6) к Mask ROM PHY и WMAC DMA + энергосберегающий `Deep Modem-Sleep` с автоматическим восстановлением соединения.
- **Полный сетевой стек на freestanding C (без `lwIP` и кучи):** `802.11` STA/AP, аутентификация и шифрование `WPA2-PSK` (`PBKDF2`/`PRF`/`CCMP`), `ARP`, `IPv4`, `ICMP`, `UDP`, `DHCP`, `DNS`, `TCP` с повторной передачей (`ARQ`).
- **Прикладные службы:** `MQTT` аплинк пакетов и статусов узла (и `MQTT 3.1.1` поверх `WebSocket` RFC 6455 с `Ed25519 JWT`), `ESP-NOW` бридж (`LVSITANOS` + Fletcher-16), синхронизация времени `TimeFetch` и доставка обновлений по `Wi-Fi TCP OTA`.

### 🪂 Потоковая дельта-OTA (`0xF0..0xF6`) и автономные ASM-установщики
- Потоковый flash-to-flash декомпрессор **RFC 1950/1951 DEFLATE / zlib** (включая корректную обработку пустых и односимвольных деревьев расстояний `zopfli`) + патчер **`bsdiff40`** + проверка подписи релиза `MCFW` по закреплённым ключам `fw.root` / `fw.owner`.
- **In-place планировщик секторов (`MCIP` / `MCRS-IP1`) и обновление флота:** расчёт графа перемещения секторов с обратным планом отката, защитой от потери питания в любой точке записи, 3-загрузочным автоматом пробного запуска (`Trial Boot FSM`) и поддержкой бесшовных обновлений по воздуху (включая `QSPI swap` на T-Echo и `MCRS-LNT take_back()` на nRF52840).
- **Доставка по всем каналам:** USB/Serial, BLE NUS, **LoRa OTA** и **Wi-Fi TCP OTA**.
- **Два ультракомпактных автономных установщика для nRF52840 (100% чистый ассемблер):**
  - `promicro-installer` (~2.6 КБ) — в **~4.6× меньше** лимита загрузочного раздела 12 КБ;
  - `t-echo-installer` (~2.2 КБ, QSPI XIP + NVMC) — в **~5.6× меньше** лимита загрузочного раздела 12 КБ.

### 📡 Полный стек MeshCore + расширения MCEP v4 и ommesh-fw
- **Репитер и Room Server:** маршрутизация `FLOOD` / `DIRECT` / `TRANSPORT_FLOOD` / `TRACE` / `MULTIPART`, детектор петель, лимит 63 хопов, настраиваемый фильтр дубликатов (`seen.size`), общий бюджет эфира `dutycycle` между репитером и комнатой, динамический `CR` по `SNR` (`4/5`..`4/8`), региональные хэштег-коды (`#Europe`, `#Russia` и др.), `Scope 0`, встроенный `Room Server`, `ro.password` + сохранённый `ACL`, защита от перебора пароля, **офлайн-архив `MCSP v2.3` (Spooler)** в выделенном разделе NOR Flash ([`docs/RFC_OFFLINE_CATCHUP.md`](docs/RFC_OFFLINE_CATCHUP.md)), защита батареи от глубокого разряда (`batt.cutoff` / `batt.resume` / `batt.sleep`) и полный справочник консольного API ([`docs/CLI_COMMANDS.md`](docs/CLI_COMMANDS.md) · [fw.ommesh.ru/commands](https://fw.ommesh.ru/commands)).
- **Компаньон (протокол v14 + MCEP v4 `0x70`):** групповые каналы (`GRP_TXT`), личные сообщения с авто-подтверждением (`TXT_MSG` + `ACK`), бинарные датаграммы `PEER_DATA (0x38)`, 32-слотовая таблица ожидаемых `ACK`, `flood.guard`, `rtpath`, пагинация `SUB_ACL_PAGE`, управляемая очередь TX (`0x70 0x09/0x0A`), прокси офлайн-догонки `MCSP v2.3` (`0x70 0x0B`), **звуковые и световые оповещения** (`alert` / `set alert.*`, BLE-фокус `0x70 0x07`, тихие часы, оффлайн-напоминания — см. [`docs/alerts/README.md`](docs/alerts/README.md) и [`docs/COMPANION_ALERTS_MCEP.md`](docs/COMPANION_ALERTS_MCEP.md)), настраиваемый таймер и стартовая страница экрана (`screen.timeout`, `screen.home`, `ui.show_clock`), реакции и сохранение состояния UI/GPS в `MCUI v2`.
- **Время, датчики и русский UI:** подписанная синхронизация времени `meshcore-time/1` + шлюз `TimeServe`, отказоустойчивое NOR-хранилище (`MCRS` / `MCLG`, миграция ключей из `LittleFS v1`, коды сбоев `E01..E08`), телеметрия `CayenneLPP` по подписке (единый драйвер 9 I2C-чипов: `AHTX0`, `BME280`, `BMP280`, `SHTC3`, `SHT4X`, `INA219`, `INA226`, `SHT3X`, `DS3231`, внутренняя температура МК `TSENS`/`TEMP`, eFuse/oversampled `ADC` АКБ), когерентный NMEA GPS-парсер с `GpsGuard` и русский страничный интерфейс для `SSD1306` OLED, `ST7735`/`ST7789` IPS TFT и `SSD1680`/`SSD1681`/`SSD1682` E-Paper (с двукратными шрифтами на больших экранах, автовыключением `screen.timeout` и выбором домашнего экрана `screen.home`).

**Периодические анонсы компаньона** (не требуют телефона). Таймеры независимы, по умолчанию оба выключены, в том числе после обновления со старой прошивки.

| Команда консоли | Действие |
|---|---|
| `set advert.interval 120` | Локальный подписанный анонс каждые 120 минут, без ретрансляции. Диапазон 60–240 мин; нечётное число округляется вниз до чётного. |
| `set flood.advert.interval 24` | Подписанный анонс с ретрансляцией каждые 24 часа. Диапазон 3–168 ч; используется область по умолчанию (без области — обычный flood). |

`get advert.interval` и `get flood.advert.interval` показывают действующие значения. Чтобы выключить конкретный таймер, задайте ему `0`. После загрузки или изменения интервала первый анонс ждёт полный интервал; пропущенные периоды не наверстываются. При совпадении таймеров сначала идёт flood, локальный анонс ждёт как минимум 5 секунд и свободной очереди. Оба используют обычную очередь передачи, ограничения эфира и действующую политику `advert.loc`. Ручная отправка анонса не меняется.

---

## 📻 Проверено на живом железе и в реальном эфире

Помимо автоматической верификации в QEMU, прошивка **ommesh-fw** проверена на реальных платах в живой городской сети MeshCore (`868 МГц`):

- **Heltec Mesh Node T096 (nRF52840 + SX1262 + KCT8103L + ST7735 160×80):**
  - Bare-metal USB 2.0 CDC-ACM (`USBD`) с обходом errata nRF52840 и автосбросом в UF2 по `1200-baud touch`;
  - Цветной экран `ST7735` с русскими страницами, кириллицей, эмодзи-иконками, автосном и вольтметром АКБ (`SAADC`);
  - Сохранность профиля во flash (ключ, каналы, контакты, `MCRS-LNT`) и двусторонний обмен `GRP_TXT`, `Self-Advert` и `X25519` личными сообщениями (`TXT_MSG` + `ACK`) через `KCT8103L`.
- **LilyGO T-Echo (nRF52840 + SX1262 + QSPI + SSD1681 200×200 E-Paper):** внешняя `QSPI` флеш-память (включая QSPI OTA swap `MCRS-IN2`), `SoftDevice S140 BLE`, `SSD1681` e-paper с крупными `2×` шрифтами и ёмкостная подсветка фронтальной кнопки.
- **ESP32-S3 / ESP32 (`Heltec V3/V4/V4 R8`, `Heltec Wireless Paper`, `M5Stack Core + E22`):** бесблобовый `Wi-Fi` + `MQTT` uplink с `TCP ARQ` и `Deep Modem-Sleep`, одновременный нативный ассемблерный `BLE 5.0` контроллер (TDM), двухпанельный `SSD1682 250×122` e-paper с `HOLD LUT`, цветной `ILI9342C 320×240` TFT, eFuse-калиброванный `SAR ADC` АКБ и внутренний датчик температуры `TSENS`.

---

## 📦 Матрица поддерживаемых плат и прошивок

<div align="center">
  <img src="docs/images/hardware-matrix.jpg" alt="ommesh-fw Supported Hardware Matrix — 12 Boards / 3 ISAs" width="100%" />
</div>

<details>
<summary><b>📊 Развернуть полную таблицу сборок (актуальный размер и статус верификации)</b></summary>

<br />

| Образ прошивки | Архитектура / МК | Радиочасть | Экран / Периферия | Беспроводные стеки | Размер `.bin` (vs MeshCore C++) | Статус верификации |
|---|---|---|---|---|---:|---|
| `promicro-repeater` | ARM / nRF52840 | SX1262 | OLED 128×64 (`SSD1306`) | LoRa + `S140 BLE` | **167 КБ (~2.1×)** | UF2, `CRC16=0`, `MCRS-NRF` OK |
| `promicro-companion` | ARM / nRF52840 | SX1262 | OLED 128×64 (`SSD1306`) | LoRa + `S140 BLE` | **171 КБ (~2.3×)** | UF2, `CRC16=0`, `MCRS-NRF` OK |
| `t-echo-repeater` | ARM / nRF52840 | SX1262 | E-Paper 200×200 (`SSD1681`) + QSPI + GPS | LoRa + `S140 BLE` | **176 КБ (~2.1×)** | UF2, `CRC16=0`, `MCRS-NRF` OK |
| `t-echo-companion` | ARM / nRF52840 | SX1262 | E-Paper 200×200 (`SSD1681`) + QSPI + GPS | LoRa + `S140 BLE` | **176 КБ (~2.3×)** | UF2, `CRC16=0`, `MCRS-NRF` OK |
| `t114-repeater` | ARM / nRF52840 | SX1262 | TFT 240×135 (`ST7789`) + GPS | LoRa + `S140 BLE` | **172 КБ (~2.4×)** | UF2, `CRC16=0`, `MCRS-NRF` OK |
| `t114-companion` | ARM / nRF52840 | SX1262 | TFT 240×135 (`ST7789`) + GPS | LoRa + `S140 BLE` | **173 КБ (~2.6×)** | UF2, `CRC16=0`, `MCRS-NRF` OK |
| `t096-companion` | ARM / nRF52840 | SX1262 + `KCT8103L` | TFT 160×80 (`ST7735`) | LoRa + `S140 BLE` | **172 КБ (~2.7×)** | **Проверен в живом эфире 868 МГц** + UF2 OK |
| `mesh-pocket-companion` | ARM / nRF52840 | SX1262 | E-Paper 250×122 (`SSD1680`) | LoRa + `S140 BLE` | **171 КБ (~2.1×)** | UF2, `CRC16=0`, `MCRS-NRF` OK |
| `xiao-c6-repeater` | RV32 / ESP32-C6 | Semtech `LR2021` | Headless + USB-Serial/JTAG | LoRa + **Zero-Blob Wi-Fi** | **315 КБ (~1.9×)** | ESP32-C6 `esptool image_info` valid |
| `xiao-c6-companion` | RV32 / ESP32-C6 | Semtech `LR2021` | Headless + USB-Serial/JTAG | LoRa + **Zero-Blob Wi-Fi** | **299 КБ (~5.0×)** | ESP32-C6 `esptool image_info` valid |
| `heltec-v4-repeater` | Xtensa / ESP32-S3 | SX1262 + FEM | OLED 128×64 (`SSD1306`) + GPS + USB | LoRa + **Zero-Blob Wi-Fi + BLE 5.0** | **317 КБ (~3.6×)** | ESP32-S3 `esptool image_info` valid |
| `heltec-v4-companion` | Xtensa / ESP32-S3 | SX1262 + FEM | OLED 128×64 (`SSD1306`) + GPS + USB | LoRa + **Zero-Blob Wi-Fi + BLE 5.0** | **308 КБ (~5.4×)** | ESP32-S3 `esptool image_info` valid |
| `heltec-v4-r8-repeater` | Xtensa / ESP32-S3R8 | SX1262 + `KCT8103L` | OLED 128×64 (`SSD1306`) + GPS + USB | LoRa + **Zero-Blob Wi-Fi + BLE 5.0** | **317 КБ (~3.7×)** | ESP32-S3 `esptool image_info` valid |
| `heltec-v4-r8-companion` | Xtensa / ESP32-S3R8 | SX1262 + `KCT8103L` | OLED 128×64 (`SSD1306`) + GPS + USB | LoRa + **Zero-Blob Wi-Fi + BLE 5.0** | **308 КБ (~5.3×)** | ESP32-S3 `esptool image_info` valid |
| `heltec-v3-repeater` | Xtensa / ESP32-S3 | SX1262 | OLED 128×64 (`SSD1306`) + UART0 | LoRa + **Zero-Blob Wi-Fi + BLE 5.0** | **317 КБ (~3.7×)** | ESP32-S3 `esptool image_info` valid |
| `heltec-v3-companion` | Xtensa / ESP32-S3 | SX1262 | OLED 128×64 (`SSD1306`) + UART0 | LoRa + **Zero-Blob Wi-Fi + BLE 5.0** | **308 КБ (~5.3×)** | ESP32-S3 `esptool image_info` valid |
| `heltec-paper-repeater` | Xtensa / ESP32-S3 | SX1262 | E-Paper 250×122 (`SSD1682`) + UART0 | LoRa + **Zero-Blob Wi-Fi + BLE 5.0** | **321 КБ (~3.4×)** | ESP32-S3 `esptool image_info` valid |
| `heltec-paper-companion` | Xtensa / ESP32-S3 | SX1262 | E-Paper 250×122 (`SSD1682`) + UART0 | LoRa + **Zero-Blob Wi-Fi + BLE 5.0** | **310 КБ (~5.1×)** | ESP32-S3 `esptool image_info` valid |
| `t3s3-repeater` | Xtensa / ESP32-S3 | SX1262 | OLED 128×64 (`SSD1306`) + USB | LoRa + **Zero-Blob Wi-Fi + BLE 5.0** | **317 КБ (~3.4×)** | ESP32-S3 `esptool image_info` valid |
| `t3s3-companion` | Xtensa / ESP32-S3 | SX1262 | OLED 128×64 (`SSD1306`) + USB | LoRa + **Zero-Blob Wi-Fi + BLE 5.0** | **308 КБ (~3.9×)** | ESP32-S3 `esptool image_info` valid |
| `m5stack-e22-repeater` | Xtensa / ESP32 (LX6) | SX1262 + E22 FEM | TFT 320×240 (`ILI9342C`) + UART0 | LoRa | **210 КБ (~2.9×)** | ESP32 `esptool image_info` valid |
| `m5stack-e22-companion` | Xtensa / ESP32 (LX6) | SX1262 + E22 FEM | TFT 320×240 (`ILI9342C`) + UART0 | LoRa | **212 КБ (~2.9×)** | ESP32 `esptool image_info` valid |
| `promicro-installer` | ARM / nRF52840 | NVMC | Автономный OTA-загрузчик (**Pure ASM**) | — | **2.6 КБ (~4.6× меньше лимита)** | Валидный образ раздела установщика |
| `t-echo-installer` | ARM / nRF52840 | QSPI + NVMC | Автономный OTA-загрузчик (**Pure ASM**) | — | **2.2 КБ (~5.6× меньше лимита)** | Валидный образ раздела установщика |

*Кратность указана по итоговому размеру готового бинарного образа `.bin` (и `.uf2` для nRF52840) относительно официальных релизов MeshCore C++ v1.19.0 (Stock SDK). Для ESP32-C6 компаньона сравнение приведено со штатной BLE-сборкой ESP32-C6; для M5Stack Core + E22 — со штатной USB-сборкой ESP32.*

</details>

---

## 🗺️ Архитектура и структура исходников

```mermaid
flowchart TB
    subgraph HW["Поддерживаемые платы (boards/* — Pure ASM + .ld)"]
        NRF["nRF52840 (ARM Thumb-2)<br/>ProMicro • T-Echo • T114 • T096 • MeshPocket<br/>+ Pure-ASM OTA Installers"]
        C6["ESP32-C6 (RISC-V RV32IMAC)<br/>XIAO ESP32-C6"]
        S3["ESP32-S3 / ESP32 (Xtensa LX7/LX6)<br/>Heltec V4/R8 • V3 • Paper • T3-S3 • M5Stack E22"]
    end

    subgraph ASM["Рукописный ассемблер (arch/{arm,rv32,xtensa}/)"]
        CRYPTO["Криптография (Pure ASM)<br/>SHA-256/512 • HMAC • AES-128<br/>Ed25519 • X25519 • Constant-Time NIST P-256"]
        HAL["Bare-Metal HAL & 2.4 ГГц Радио (Pure ASM)<br/>Startup • USBD • SPIM/SPI2 • TWIM • ADC/TSENS • Flash/QSPI • Displays<br/>SoftDevice S140 • Zero-Blob Wi-Fi WMAC • Pure-ASM BLE 5.0/5.3"]
    end

    subgraph CORE["Единое ядро на Freestanding C (src/* — 0 libc, 0 heap, 0 SDK)"]
        MESH["MeshCore & CLI (src/core, src/app)<br/>Packet Codec • SeenTable • Flood/Direct/Trace<br/>Full CLI Parity + ACL • Companion v14 • Room Server"]
        NET["Сеть, BLE Host и OTA (src/net, src/ble, src/ota)<br/>802.11 + WPA2-PSK + TCP/IP + MQTT Uplink<br/>BLE LESC NUS/SMP • Streaming OTA (zlib + bsdiff40 + MCIP)"]
        EXT["Радио, датчики, хранилище и UI (src/radio, src/hal, src/proto, src/runtime)<br/>SX1262 / LR2021 • 9-Chip I2C Sensors • MCEP v4 / Spooler / Regions / TimeSync<br/>NOR Safe Store / MCUI v2 • CayenneLPP • GPS • Русский UI"]
    end

    HW --> ASM --> CORE
```

```text
compat.json               # Сопоставление версий ommesh-fw с протоколом MeshCore и MCEP v4
include/                  # Единые ассемблерные константы (*_consts.inc) и общие таблицы rodata/*.inc
src/                      # Единая кросс-архитектурная кодовая база на Freestanding C (0 libc, 0 heap)
  ├── include/            # Внутренние заголовки (mc_types.h, mc_consts.h, mc_core.h, mc_ble.h, mc_net.h, ...)
  ├── runtime/            # Минимальный рантайм вместо libc: mem.c, str.c, math64.c
  ├── core/               # packet.c, advert.c, radio_math.c, mesh.c, powersave.c, companion*.c, comp_alerts.c,
  │                       #   repeater_{cli,admin,storage}.c, cli_{common,ext,net_ota,regions}.c, v119_cli.c, ...
  ├── ble/                # Хост-стек BLE LESC: ble_crypto.c (CMAC/f4/f5/f6/g2/ah), att.c (NUS), smp.c
  ├── net/                # Бесблобовый стек: wifi_mac.c, wpa2_crypto.c, net_ip.c, net_tcp.c,
  │                       #   wifi_apps.c, wifi_runtime.c, mqtt_uplink.c
  ├── ota/                # inflate.c (DEFLATE/zlib), release.c (MCFW), inplace.c (MCIP), ota.c, fwshare.c, fwpull.c
  ├── proto/              # mcep_ext.c, spooler.c, mcsp_proxy.c, region_room.c, timesync.c, timeserve.c,
  │                       #   bridge_net.c, storage_fs.c, lpp_sensors.c, gps_nmea.c, ui_{engine,canvas,remote,resources}.c
  ├── radio/              # Драйверы LoRa-трансиверов: sx1262.c (ARM/Xtensa), lr2021.c (RV32)
  ├── hal/                # Единый 9-чиповый драйвер I2C-датчиков: i2c_sensors.c
  └── app/                # app_common.c (с inline SRAM NVMC self-updater), app_repeater.c, app_companion.c
arch/                     # Рукописный ассемблер (.S/.inc) под каждую архитектуру (0 C/C++ и бинарных блобов)
  arm/                    # ARM Cortex-M4F (Thumb-2, nRF52840)
  rv32/                   # RISC-V RV32IMAC (ESP32-C6)
  xtensa/                 # Xtensa LX7 / LX6 (ESP32-S3, ESP32)
    ├── crypto/           # sha256.S, sha512.S, aes128.S, ed25519.S (Curve25519 + X25519)
    ├── ble/              # p256.S (константное по времени скалярное умножение NIST P-256)
    ├── core/             # xt_div.S (Xtensa: целочисленное деление без запрещённых опкодов)
    └── hal/              # startup, clock/RTC/WDT, GPIO/SPI/I2C/displays, USB/UART, flash/QSPI/RNG,
                          #   softdevice_svc.S (ARM), wifi_c6.S & ble_c6.S (RV32), wifi_s3.S & ble_s3.S (Xtensa)
boards/                   # Конфигурации пинов (board.S), линкер-скрипты (.ld) и Pure-ASM установщики (nRF52840)
tests/                    # Единые автономные тестовые наборы под QEMU (ARM, RV32, Xtensa)
tools/
  toolchain.py            # Сборщик C + ASM для 3 архитектур (LLVM clang/lld + xtensa-esp-elf + esptool)
  elf2uf2.py              # Генератор UF2 с MCRS-NRF SHA-256 трейлером и zero-CRC компенсацией (CRC16 == 0)
  verify_all.py           # Полный конвейер проверки гигиены кода, всех QEMU-наборов и сборки всех прошивок
  symbol_index.py         # Быстрая кросс-архитектурная навигация по символам, ссылкам и платам
  package_release.py      # Упаковка и подпись релизов (.mcfw + .mcfd дельты) для fw.ommesh.ru
docs/
  CLI_COMMANDS.md         # Полный справочник консольных команд CLI (Repeater / Room Server / Companion)
  COMPANION_ALERTS_MCEP.md # Спецификация оповещений компаньона и MCEP v4
  alerts/README.md        # Схемы подключения пьезопищалки и внешнего LED для устройств Ommesh
  RFC_OFFLINE_CATCHUP.md  # Спецификация офлайн-доставки сообщений MCSP v2.3 (Spooler + MCEP 0x0B)
  FLOWS.md                # Карта плат и сквозные потоки подсистем
  OTA_MIGRATION_PLAN.md   # Регламент сборки, подписи и OTA-обновления флота ommesh-fw
  SYMBOL_MAP.md           # Кросс-архитектурная карта символов
  ABI_SPEC.md             # Спецификация регистровых конвенций и структур в памяти для ARM/RV32/Xtensa
  PHASE2_SUBSYSTEM_SPEC.md # Спецификация подсистем OTA, BLE LESC, MCEP v4, хранилища и UI
```

---

## 🚀 Сборка и проверка

### 1. Полная сборка всех прошивок + прогон всех QEMU-сюитов
```powershell
python tools/verify_all.py
```
Скрипт проверяет гигиену дерева исходников (отсутствие высокоуровневого кода и бинарных блобов в ассемблерных каталогах `arch/`, `boards/`, `include/` и отсутствие C++/бинарных блобов в `src/`), собирает и исполняет в QEMU (`qemu-arm-static`, `qemu-riscv32-static`, `qemu-xtensa-static`) весь кросс-архитектурный набор тестов (криптография, протокол, консольный API, BLE, Wi-Fi/TCP/MQTT, OTA, UI, I2C-сенсоры и аппаратные моки), проверяет дизассемблер Xtensa, а затем собирает и валидирует все прошивки и установщики в `dist/`.

### 2. Сборка отдельной платы и роли
```powershell
# Heltec Mesh Node T096 (nRF52840 Companion -> dist/t096-companion.uf2)
python tools/toolchain.py build --board t096 --role companion

# nRF52840 Pro Micro / Faketec (Repeater -> dist/promicro-repeater.uf2)
python tools/toolchain.py build --board promicro --role repeater

# Seeed XIAO ESP32-C6 + LR2021 (Repeater -> dist/xiao-c6-repeater.bin)
python tools/toolchain.py build --board xiao-c6 --role repeater

# Heltec WiFi LoRa 32 V4 (ESP32-S3 Companion -> dist/heltec-v4-companion.bin)
python tools/toolchain.py build --board heltec-v4 --role companion
```

### 3. Прошивка плат nRF52840 по UF2 и OTA-обновление
Переведите плату в UF2-режим (двойное нажатие `RST` либо автоматический `1200-baud touch` на COM-порту) и скопируйте готовый файл `dist/<board>-<role>.uf2` на появившийся USB-накопитель (`HT-n5262G`, `FTHR840`, `TECHOBOOT` и т.д.). Все пользовательские разделы настроек и ключи сохраняются нетронутыми! Для удалённого обновления существующих узлов по воздуху/USB см. [`docs/OTA_MIGRATION_PLAN.md`](docs/OTA_MIGRATION_PLAN.md).

---

## 📄 Лицензия и благодарности

Проект распространяется под лицензией **[MIT](LICENSE)**.
Создано на основе протокола [MeshCore](https://github.com/meshcore-dev/MeshCore).

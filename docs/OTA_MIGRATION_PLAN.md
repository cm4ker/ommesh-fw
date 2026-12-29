# Регламент сборки, подписи и OTA-обновления флота `ommesh-fw`

Документ описывает сквозной процесс сборки, криптографической подписи и удалённого OTA-обновления всех **12 поддерживаемых плат** `ommesh-fw` (репитеры и компаньоны) с закреплённым корневым ключом `nw.ommesh.ru` (`7da3cdc4aca52140a5e650646d58df737625536027bd16e78fa50f1b88a012ea`) через Wi-Fi, USB, BLE и LoRa.

---

## 1. Матрица плат и режимы OTA

| Плата | MCU / Архитектура | Slug в `ota-sign` | Роли | Режим OTA | Откат (`Trial Boot FSM`) | Примечание |
|---|---|---|---|---|---|---|
| `heltec-v4` | ESP32-S3 (Xtensa LX7) | `heltec-v4` | repeater, companion | Dual-slot (`.mcfw` / `.mcfd`) | **Авто (3 бута)** + `fw rollback` | Wi-Fi `start ota`, LoRa, USB/TCP, нативный BLE 5.0 |
| `heltec-v4-r8` | ESP32-S3R8 (Xtensa LX7) | `heltec-v4-r8` | repeater, companion | Dual-slot (`.mcfw` / `.mcfd`) | **Авто (3 бута)** + `fw rollback` | То же (`KCT8103L`, Octal PSRAM) |
| `heltec-v3` | ESP32-S3 (Xtensa LX7) | `heltec-v3` | repeater, companion | Dual-slot (`.mcfw` / `.mcfd`) | **Авто (3 бута)** + `fw rollback` | То же |
| `heltec-paper` | ESP32-S3 (Xtensa LX7) | `heltec-paper` | repeater, companion | Dual-slot (`.mcfw` / `.mcfd`) | **Авто (3 бута)** + `fw rollback` | То же |
| `t3s3` | ESP32-S3 (Xtensa LX7) | `t3s3` | repeater, companion | Dual-slot (`.mcfw` / `.mcfd`) | **Авто (3 бута)** + `fw rollback` | То же |
| `m5stack-e22` | ESP32 (Xtensa LX6) | `m5stack-e22` | repeater, companion | Dual-slot (`.mcfw` / `.mcfd`) | **Авто (3 бута)** + `fw rollback` | LoRa, USB/UART0 |
| `xiao-c6` | ESP32-C6 (RV32) | `xiao-c6` | repeater, companion | Dual-slot (`.mcfw` / `.mcfd`) | **Авто (3 бута)** + `fw rollback` | Wi-Fi `start ota`, LoRa, USB/TCP |
| `t-echo` | nRF52840 + QSPI (ARM) | `t-echo` | repeater, companion | QSPI swap `MCRS-IN2` (`.mcfw` / `.mcfd`) | **Авто (3 бута)** + `fw rollback` | SoftDevice S140 BLE + QSPI staging `0x110000` (896 KiB) |
| `promicro` | nRF52840 (ARM) | `promicro` | repeater, companion | In-place `.mcfd` / `.mcfw` (`MCIP`) | **Авто / `--allow-no-rollback`** | При старте компаньон сам делает `MCRS-LNT` `take_back()` |
| `t114` | nRF52840 (ARM) | `heltec-t114` | repeater, companion | In-place `.mcfd` / `.mcfw` (`MCIP`) | **Авто / `--allow-no-rollback`** | То же |
| `t096` | nRF52840 (ARM) | `heltec-t096` | companion | In-place `.mcfd` / `.mcfw` (`MCIP`) | **Авто / `--allow-no-rollback`** | То же (staging `224 KiB`, LoRa-лимит `149 KiB`) |
| `mesh-pocket` | nRF52840 (ARM) | `heltec-mesh-pocket` | companion | In-place `.mcfd` / `.mcfw` (`MCIP`) | **Авто / `--allow-no-rollback`** | То же |

> **Когда на `promicro` / `t114` / `t096` / `mesh-pocket` требуется `--allow-no-rollback`:**
> In-place инсталлер (`MCRS-IP1`) строит прямой план установки и обратный план отката в области staging (`224–284 KiB`). Если базовый образ значительно крупнее нового и обратный план отката не помещается рядом в staging, `COMMIT` возвращает `OTA_ERR_NO_ROLLBACK_SPACE (18)` и принимает явное подтверждение `COMMIT(flag=0x01)` (`--allow-no-rollback`). При обновлениях между сборками `ommesh-fw` компактного размера оба плана помещаются штатно.

---

## 2. Сборка и подпись релиза (ключ `nw.ommesh.ru`)

### Шаг 2.1. Подготовить базовые `.mcfw` предыдущих релизов (для дельт `.mcfd`)
```powershell
mkdir build\ota_bases
# Скопируйте или скачайте предыдущие релизные *.mcfw в build\ota_bases для генерации компактных бинарных дельт .mcfd
```

### Шаг 2.2. Собрать все прошивки и инсталлеры с вшитым `MCFW_COUNTER` и `MCFW_ROOT` (`nw.ommesh.ru`)
```powershell
$env:MCFW_COUNTER = "300"
$env:MCFW_ROOT    = "7da3cdc4aca52140a5e650646d58df737625536027bd16e78fa50f1b88a012ea"
python tools/verify_all.py --json-out build/verify-report.json
```
Что это гарантирует:
- В `.mcrs`, `OTA_INFO (0xF5)`, `MCEP SUB_INFO (0x70 0x00)` и `ReleasePolicy.min_counter` всех прошивок зашит монотонный счётчик `counter = 300`.
- Вшитый дефолтный `MCFW_ROOT = 7da3cdc4...` активен сразу после загрузки на всех 3 ISA (если в flash `Prefs` явно прописан другой `ota_root=`, приоритет остаётся у flash).

### Шаг 2.3. Упаковать и подписать `.mcfw` + `.mcfd` (проверяет совпадение fingerprint `7da3cdc4...`)
```powershell
# Ключ передаётся через переменную окружения MCFW_ROOT_KEY (hex 32B) или --root-key <file>
python tools/package_release.py `
  --dist dist `
  --out build/release-r300 `
  --report build/verify-report.json `
  --notes-out build/release-notes.md `
  --tag 1 `
  --counter 300 `
  --channel dev `
  --sign `
  --base-dir build/ota_bases
```
На выходе в `build/release-r300/`:
- `*.mcfw` — подписанные образы всех поддерживаемых целей;
- `*.mcfd` — проверенные `tools/ota_sign.py verify --base` бинарные дельты;
- `root.txt`, `DELTAS.md`, `migration-manifest.json`, `SHA256SUMS.txt`.

---

## 3. Доставка обновлений по каналам

### A. ESP32-S3 / ESP32-C6 (Wi-Fi HTTP / TCP) — с полным автооткатом
```powershell
# В консоли или удалённо по LoRa выполнить `start ota`: ответ содержит пароль точки доступа
# MeshCore-OTA-xxxx и 6-значный code; имя сети, пароль и code новые при каждом запуске;
# для TCP :5000 сначала выполнить `fw tcp`:
curl --data-binary @build\release-r300\heltec-v4-repeater-*.mcfw `
  "http://<node-ip-or-192.168.4.1>/update?code=<CODE>"
```

### B. USB / BLE / LoRa OTA (`ommesh-fw` и клиент Ommesh)
- **Компаньоны и репитеры ESP32 / T-Echo:** поддерживают загрузку полного `.mcfw` или дельты `.mcfd` с автоматическим откатом по `Trial Boot FSM` (3 неподтверждённые загрузки) или ручной командой `fw rollback`.
- **nRF52840 без QSPI (`promicro`, `t114`, `t096`, `mesh-pocket`):** используют потоковую in-place установку (`MCIP`). После перезагрузки компаньон автоматически читает контакты/каналы/ключи из `MCRS-LNT`, инициализирует SX1262, подтверждает trial и выполняет `mc_companion_lnt_take_back()` — переносит данные обратно в `COMPANION_REGION` и обнуляет маркер `"MCRS-LNT"`.

---

## 4. Поэтапный выкат (Bench → Canary → Fleet)

1. **Стенд на столе (обязательный бекап flash до теста!):**
   - `heltec-v4-repeater` (Wi-Fi + LoRa OTA → проверка настроек/ACL/телеметрии → `fw rollback` → повторный апгрейд).
   - `xiao-c6-repeater` (USB/LoRa OTA → проверка LR2021 + `otadata` rollback).
   - `t-echo-companion` / `t-echo-repeater` (QSPI swap → проверка BLE S140 + e-paper + `fw rollback`).
   - `t096-companion` или `promicro-companion` (in-place delta → проверка `MCRS-LNT` `take_back()`, BLE с телефоном, перезагрузка, повторное обновление).
2. **Канарейки (7 дней на канале `dev`):**
   - 2–3 доступных ESP32/T-Echo репитера → затем 1–2 nRF52840 узла.
3. **Основной флот (`promote` в `stable`):**
   - После 7 дней без инцидентов переподписать релиз с `--channel stable` (тот же `--counter`) и раздать через `nw.ommesh.ru` / `fw.auto`.

---

## 5. Совместимость настроек и важные ограничения при обновлении

- При чтении устаревших форматов записей `Prefs` импорт автоматически преобразует единицы измерения задержек, порога помех, `multi_acks`, интервала AGC (шаг 4 с → секунды) и интервала GPS (минуты → секунды), не переинтерпретируя собственные записи текущей прошивки.
- `adc_mult=0` остаётся автоматической калибровкой платы. При переносе ненулевой ручной поправки из старых форматов выполняется пересчёт делителя под схему платы; это преобразование формата не заменяет сверку напряжения мультиметром (подробнее — в [`docs/ADC_CALIBRATION.md`](ADC_CALIBRATION.md)).
- На ESP32-S3 при смене формата записей BLE-пар переподключите телефон с новым сопряжением: PIN и BLE-пара хранятся раздельно, а несовместимые устаревшие записи бондинга игнорируются без порчи хранилища.
- Для ACL репитера читаются валидные записи до полного размера сектора, включая хвост `TS` с отметками времени. Ограничение активной ACL в 16 записей не меняется. Сохраните список ACL и полный дамп флеша **до** крупного обновления.
- `fw rollback` переключает слот приложения, а не откатывает общие разделы настроек.
- Канал `Public` создаётся по умолчанию, если слот 0 не задан явно. Храните дамп flash и приватный ключ только локально.

# План OTA-миграции флота `meshcore-rs` → `ommesh-fw`

Документ описывает сквозной процесс перевода всех **10 плат** (репитеры и компаньоны) с `meshcore-rs` (с закреплённым рутовым ключом `nw.ommesh.ru`: `7da3cdc4aca52140a5e650646d58df737625536027bd16e78fa50f1b88a012ea`) на `ommesh-fw` (`meshcore_asm`) через существующие OTA-каналы.

---

## 1. Матрица плат и режимы миграции

| Плата | MCU / Архитектура | Slug в `ota-sign` | Роли | Режим OTA из `meshcore-rs` | Откат на `meshcore-rs` | Примечание |
|---|---|---|---|---|---|---|
| `heltec-v4` | ESP32-S3 (Xtensa) | `heltec-v4` | repeater, companion | Dual-slot (`.mcfw` / `.mcfd`) | **Авто (3 бута)** + `fw rollback` | Wi-Fi `start ota`, LoRa, USB/TCP, нативный BLE 5.0 |
| `heltec-v3` | ESP32-S3 (Xtensa) | `heltec-v3` | repeater, companion | Dual-slot (`.mcfw` / `.mcfd`) | **Авто (3 бута)** + `fw rollback` | То же |
| `heltec-paper` | ESP32-S3 (Xtensa) | `heltec-paper` | repeater, companion | Dual-slot (`.mcfw` / `.mcfd`) | **Авто (3 бута)** + `fw rollback` | То же |
| `t3s3` | ESP32-S3 (Xtensa) | `t3s3` | repeater, companion | Dual-slot (`.mcfw` / `.mcfd`) | **Авто (3 бута)** + `fw rollback` | То же |
| `xiao-c6` | ESP32-C6 (RV32) | `xiao-c6` | repeater, companion | Dual-slot (`.mcfw` / `.mcfd`) | **Авто (3 бута)** + `fw rollback` | Wi-Fi `start ota`, LoRa, USB/TCP (BLE пока через USB/ATT-туннель) |
| `t-echo` | nRF52840 + QSPI (ARM) | `t-echo` | repeater, companion | QSPI swap `MCRS-IN2` (`.mcfw` / `.mcfd`) | **Авто (3 бута)** + `fw rollback` | SoftDevice S140 BLE + QSPI staging `0x110000` (896 KiB) |
| `promicro` | nRF52840 (ARM) | `promicro` | repeater, companion | **Только дельта `.mcfd`** (`MCIP`) | **`--allow-no-rollback`** | `meshcore-rs >= 0.9.0-dev.24` (с #25); при старте компаньон сам делает `MCRS-LNT` `take_back()` |
| `t114` | nRF52840 (ARM) | `heltec-t114` | repeater, companion | **Только дельта `.mcfd`** (`MCIP`) | **`--allow-no-rollback`** | То же |
| `t096` | nRF52840 (ARM) | `heltec-t096` | companion | **Только дельта `.mcfd`** (`MCIP`) | **`--allow-no-rollback`** | То же (staging `224 KiB`, LoRa-лимит `149 KiB`) |
| `mesh-pocket` | nRF52840 (ARM) | `heltec-mesh-pocket` | companion | **Только дельта `.mcfd`** (`MCIP`) | **`--allow-no-rollback`** | То же |

> **Почему на `promicro` / `t114` / `t096` / `mesh-pocket` требуется `--allow-no-rollback`:**
> Инсталлер `meshcore-rs` (`MCRS-IP1`) строит прямой план `360 KiB Rust → 119 KiB ASM` (~120 KiB, помещается в `224–284 KiB` staging), но обратный план отката `119 KiB ASM → 360 KiB Rust` занимает >360 KiB и не помещается рядом в staging. Начиная с `meshcore-rs 0.9.0-dev.24` (#25), `COMMIT` возвращает `OTA_ERR_NO_ROLLBACK_SPACE (18)` и принимает явное подтверждение `COMMIT(flag=0x01)` (`--allow-no-rollback` в `ota_app.py` / `meshcore_ota.py`). Узлы на версиях **старше `0.9.0-dev.24`** сначала обновляются штатной дельтой до `0.9.0-dev.29` (или прошиваются `.uf2` по USB).

---

## 2. Сборка и подпись миграционного релиза (ключ `nw.ommesh.ru`)

### Шаг 2.1. Скачать базовые `.mcfw` текущего боевого `meshcore-rs` (для дельт `.mcfd`)
```powershell
mkdir build\rs_bases
gh release download v0.9.0-dev.29-r291 -R <meshcore-rs-repo> -D build\rs_bases -p "*.mcfw"
# При наличии нод на предыдущих релизах (stable / r287) — скачать их в отдельные папки build\rs_bases_r287 и т.д.
```

### Шаг 2.2. Собрать все 18 прошивок + 2 инсталлера с вшитым `MCFW_COUNTER` (> 291) и `MCFW_ROOT` (`nw.ommesh.ru`)
```powershell
$env:MCFW_COUNTER = "300"
$env:MCFW_ROOT    = "7da3cdc4aca52140a5e650646d58df737625536027bd16e78fa50f1b88a012ea"
python tools/verify_all.py --json-out build/verify-report.json
```
Что это гарантирует:
- В `.mcrs`, `OTA_INFO (0xF5)`, `MCRS SUB_INFO (0x70 0x00)` и `ReleasePolicy.min_counter` всех 18 прошивок зашит `counter = 300` (выше боевого `r291`).
- Вшитый дефолтный `MCFW_ROOT = 7da3cdc4...` активен сразу после загрузки на всех 3 ISA (если в flash `Prefs` явно прописан другой `ota_root=`, приоритет у flash, как в `meshcore-rs`).

### Шаг 2.3. Упаковать и подписать `.mcfw` + `.mcfd` (проверяет совпадение fingerprint `7da3cdc4...`)
```powershell
# Ключ передаётся через переменную окружения MCFW_ROOT_KEY (hex 32B) или --root-key <file>
python tools/package_release.py `
  --dist dist `
  --out build/release-r300 `
  --report build/verify-report.json `
  --notes-out build/release-notes.md `
  --tag 0.9.0-asm.1 `
  --counter 300 `
  --channel dev `
  --sign `
  --base-dir build/rs_bases
```
На выходе в `build/release-r300/`:
- `*.mcfw` — подписанные образы всех 18 целей (`<ota-board>-<role>-0.9.0-asm.1-r300.mcfw`);
- `*.from-r291.mcfd` — проверенные `ota-sign verify --base` бинарные дельты;
- `root.txt`, `DELTAS.md`, `migration-manifest.json`, `SHA256SUMS.txt`.

---

## 3. Команды обновления по типам нод

### A. ESP32-S3 / ESP32-C6 репитеры (Wi-Fi / LoRa / USB) — с полным автооткатом
```powershell
# 1) Через Wi-Fi (в консоли/удалённо по LoRa выполнить `start ota`: ответ содержит пароль точки доступа
#    MeshCore-OTA-xxxx и 6-значный code; имя сети, пароль и code новые при каждом запуске; для TCP :5000 сначала выполнить `fw tcp`):
curl --data-binary @build\release-r300\heltec-v4-repeater-0.9.0-asm.1-r300.mcfw `
  "http://<node-ip-or-192.168.4.1>/update?code=<CODE>"

# 2) Через LoRa (delta автоматически берётся из --images):
python C:\projects\meshcore_rust\tools\ota-lora\meshcore_ota.py `
  --port COM4 --node <NODE_NAME> --password-file pw.txt `
  --images build\rs_bases `
  build\release-r300\heltec-v4-repeater-0.9.0-asm.1-r300.mcfw
```

### B. LilyGO T-Echo (BLE / USB / LoRa) — QSPI swap с полным автооткатом
```powershell
# По BLE или USB (для репитера предварительно `start ota ble` и подставить --pin):
python C:\projects\meshcore_rust\tools\ota-app\ota_app.py `
  --port COM5 --images build\rs_bases `
  build\release-r300\t-echo-companion-0.9.0-asm.1-r300.mcfw
```

### C. nRF52840 без QSPI (`promicro`, `t114`, `t096`, `mesh-pocket`) — in-place дельта + `--allow-no-rollback`
```powershell
# 1) Убедиться, что нода на meshcore-rs >= 0.9.0-dev.24:
python C:\projects\meshcore_rust\tools\ota-app\ota_app.py --port COM6 --info

# 2) Убедиться, что точный базовый .bin (extracted из базового .mcfw через `ota-sign extract`) лежит в --images!
# 3) Отправить обновление (для компаньона по USB/BLE):
python C:\projects\meshcore_rust\tools\ota-app\ota_app.py `
  --port COM6 --images build\rs_base_bins --allow-no-rollback `
  build\release-r300\heltec-t096-companion-0.9.0-asm.1-r300.mcfw

# Или для репитера по LoRa:
python C:\projects\meshcore_rust\tools\ota-lora\meshcore_ota.py `
  --port COM4 --node <NODE_NAME> --password-file pw.txt `
  --images build\rs_base_bins --allow-no-rollback `
  build\release-r300\promicro-repeater-0.9.0-asm.1-r300.mcfw
```
> После ребута на `meshcore_asm` компаньон автоматически читает контакты/каналы/ключи из `MCRS-LNT`, инициализирует SX1262, подтверждает trial и выполняет `mc_companion_lnt_take_back()` — переносит все данные обратно в `COMPANION_REGION` и обнуляет маркер `"MCRS-LNT"`.

---

## 4. Поэтапный выкат (Bench → Canary → Fleet)

1. **Стенд на столе (обязательный бекап flash до теста!):**
   - `heltec-v4-repeater` (Wi-Fi + LoRa OTA → проверка настроек/ACL/телеметрии → `fw rollback` назад на `meshcore-rs` → повторный апгрейд).
   - `xiao-c6-repeater` (USB/LoRa OTA → проверка LR2021 + `otadata` rollback).
   - `t-echo-companion` / `t-echo-repeater` (QSPI swap → проверка BLE S140 + e-paper + `fw rollback`).
   - `t096-companion` или `promicro-companion` (in-place delta `--allow-no-rollback` → проверка `MCRS-LNT` `take_back()`, BLE с телефоном, перезагрузка, повторное обновление `ASM → ASM`).
2. **Канарейки (7 дней на канале `dev`):**
   - 2–3 доступных ESP32/T-Echo репитера → затем 1–2 nRF52840 узла.
3. **Основной флот (`promote` в `stable`):**
   - После 7 дней без инцидентов переподписать релиз с `--channel stable` (тот же `--counter`) и раздать через `nw.ommesh.ru` / `fw.auto` (ESP32 и T-Echo) и ручными скриптами (`promicro`/`t114`/`t096`/`mesh-pocket`).

## RS r291 → FW: проверка настроек и ограничения

- RS сохраняет задержки, порог помех и multi-ACK под другими именами. Интервал AGC у RS хранится с шагом в 4 секунды, а в FW — в секундах. Интервал GPS репитера у RS хранится в минутах. Импорт должен преобразовывать единицы, не переинтерпретируя собственные записи FW.
- `adc_mult=0` остаётся автоматической калибровкой платы. Ненулевое значение r291 на V3/V4 переводится через `m × 4.9 / 5.42`, на T096/T114/Mesh Pocket/Pro Micro через `m × 4096 / 3600`, у T-Echo Repeater через `m × 4096 / 3000`. У Heltec Wireless Paper единицы совпадают. RS не применяет ручную поправку на T3-S3, XIAO C6 и T-Echo Companion, поэтому импорт оставляет штатное поведение. Это преобразование формата, не замена проверки напряжения мультиметром.
- На ESP32-S3 после перехода переподключите телефон с новым сопряжением: PIN и BLE-пара — разные записи. Старые 41-байтные записи RS не подаются в 50-байтный декодер FW. Сохранённая запись не стирается при загрузке.
- Для ACL репитера читаются валидные записи MCRS до полного размера сектора, включая хвост `TS` с отметками времени. Ограничение активной ACL FW в 16 записей не меняется. Проверьте права администраторов и сохраните список ACL **до** миграции; это не таблица прямых соседей.
- `fw rollback` переключает приложение, а не восстанавливает общие разделы настроек. Сохраните полный дамп флеша до перехода. После записи FW старый RS может прочитать более свежую запись FW и проигнорировать или иначе истолковать часть полей. Не стирайте рабочий репитер, чтобы проверить поддержку OTA.
- Обе прошивки создают канал Public по умолчанию и не считают отсутствующую запись слота 0 явным запретом; проверьте его после запуска. Для переноса состояния контактов сверх ключей/каналов, настроек комнаты, датчиков, моста и доверенных источников времени не заявляется полный паритет. Экспорт истории Ommesh храните отдельно; храните дамп и приватный ключ только локально.
- Ввод настроек заново устраняет ошибки импорта, но не изменяет возможности Wi-Fi/TCP этих сборок и не гарантирует, что обрывы BLE или Wi-Fi исчезнут. Сравнение на физической плате с новым сопряжением остаётся необходимым.

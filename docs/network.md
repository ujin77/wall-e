# Керування через Wi-Fi

```
Mac (wall-e-gui) ──Wi-Fi, TCP 5555──▶ Pi (robot-tank-bridge) ──UART /dev/ttyTank──▶ Blue Pill
```

Міст передає байти без змін, тому по мережі йде той самий текстовий протокол, що й по UART
([`protocol.md`](protocol.md)). Прошивку міняти не треба.

## Pi

Ansible-роль `robot_pi` (типово `robot_bridge_enabled: true`):

* ставить systemd-сервіс `wall-e-bridge` (`robot-tank-bridge` з venv, від імені `robot_user`, перезапуск при падінні);
* ставить `avahi-daemon` і оголошує сервіс `_wall-e._tcp` (ім'я `wall-e (<hostname>)`), заодно Pi доступна як `<hostname>.local`;
* перезапускає міст, коли оновився код.

| Змінна | Типово | Що робить |
|---|---|---|
| `robot_bridge_enabled` | `true` | `false` — зупинити, вимкнути й прибрати сервіс |
| `robot_bridge_host` | `0.0.0.0` | адреса, на якій слухати |
| `robot_bridge_port` | `5555` | TCP-порт |
| `robot_bridge_mdns` | `true` | оголошення через avahi |
| `robot_bridge_mdns_name` | `wall-e (%h)` | ім'я в списку GUI, `%h` — hostname |

Вручну, без Ansible: `robot-tank-bridge --serial /dev/ttyTank --port 5555 -v`.

Перевірка:

```bash
systemctl status wall-e-bridge
journalctl -u wall-e-bridge -f        # хто підключився, причина відключення
avahi-browse -rt _wall-e._tcp         # пакет avahi-utils
```

## Mac

* GUI: пункт «Wi-Fi: …» у списку портів (знаходиться через mDNS, потрібен пакет `zeroconf` — він в extra `gui`),
  або вписати `wall-e.local`, `wall-e.local:5555`, `192.168.1.50`, `tcp://host:port`. Без порту — 5555.
  Поле «Швидкість» для мережі не має значення: швидкість UART задає міст на Pi.
* CLI: `robot-tank --port wall-e.local status` (так само працює на самій Pi: `--port localhost:5555`).

## Правила мосту і безпека руху

* Один клієнт одночасно. Нове підключення **перехоплює** танк у старого: після обриву Wi-Fi старе
  TCP-з'єднання може ще хвилинами висіти напіввідкритим, а перепідключитися треба одразу.
* Коли клієнт відключився (закрив GUI, натиснув «Відключити», TCP-обрив), міст надсилає `S` — плавну зупинку.
  Тому `robot-tank --port … move 300 300` без `--hold` через міст рушить лише на мить.
* Якщо зв'язок пропав «тихо» (Mac вийшов з зони Wi-Fi), міст про це довідається не одразу
  (TCP keepalive ≈ 15 с). Зупиняє танк **failsafe прошивки**: GUI шле keepalive кожні 150 мс,
  без них через `T` мс (типово 500) мотори плавно стають. Не вимикай failsafe (`T 0`), коли керуєш через Wi-Fi.
* Серійний порт міст відкриває лише на час сесії: коли ніхто не підключений, `robot-tank` на Pi працює з `/dev/ttyTank` напряму.
  Виняток — увімкнена MQTT-телеметрія: тоді порт відкритий завжди, а на Pi треба `robot-tank --port localhost:5555`.
* Автентифікації немає: будь-хто в цій мережі, хто дістане порт 5555, може керувати танком.
  У чужій мережі обмеж `robot_bridge_host` конкретною адресою або закрий порт фаєрволом.

## MQTT-телеметрія

Міст може раз на секунду опитувати контролер (`Q`, `B` та `I`) і публікувати результат на MQTT-брокер.
Вмикається, коли задано брокер; потрібен extra `mqtt` (`pip install 'robot-pi[mqtt]'`, Ansible ставить сам).

| Топік | Що там |
|---|---|
| `<topic>/telemetry` | JSON раз на інтервал, див. нижче |
| `<topic>/telemetry/<поле>` | те саме, кожне поле окремим топіком: `wall-e/telemetry/battery_mv` → `13200`, `…/failsafe` → `false`, без заміру батареї — `null` |
| `<topic>/event` | асинхронні рядки прошивки як є: `EV BOOT tank_fw 0.4.0`, `EV FAILSAFE`, `EV NOFRAM`, `EV NOINA` |
| `<topic>/status` | `online` / `offline`, retained; `offline` — також last will (Pi зникла з мережі) |

```json
{"ts": 1797415104.63, "mcu_online": true,
 "target_left": 0, "target_right": 0, "current_left": 0, "current_right": 0, "failsafe": false,
 "battery_mv": 13200, "battery_block_mv": 13190,
 "battery_ma": 1840, "battery_block_ma": 1905, "battery_over_range": false, "client_connected": false,
 "pi_cpu_temp": 48.3, "pi_cpu_percent": 7.5, "pi_cpu_freq_mhz": 1500, "pi_load1": 0.42,
 "pi_mem_used_percent": 25.0, "pi_disk_used_percent": 31.2, "pi_throttled": 0,
 "pi_undervoltage": false, "pi_undervoltage_seen": false, "pi_wifi_rssi": -58, "pi_uptime": 12345}
```

`target_*`/`current_*`/`failsafe` — з `ST`, `battery_mv`/`battery_block_mv` — з `BAT` (`null`, якщо `B` відповів `ERR NODATA`),
`battery_ma`/`battery_block_ma`/`battery_over_range` — струм батареї з `CUR` (`null` без INA226 або з прошивкою до 0.5.0),
`client_connected` — чи керує зараз хтось через міст, `ts` — Unix-час на Pi.
`mcu_online: false` — контролер цього разу не опитувався (порт не відкрився, немає відповіді
або опитування на паузі, див. нижче): поля STM32 тоді `null`, а стан Pi все одно публікується.

Поля `pi_*` — стан самої Raspberry Pi, з `/proc` і `/sys` (без `null` лише на Pi):

| Поле | Що це |
|---|---|
| `pi_cpu_temp` | температура SoC, °C |
| `pi_cpu_percent` | завантаження CPU (усі ядра) з попереднього повідомлення, % |
| `pi_cpu_freq_mhz`, `pi_load1` | поточна частота ядра 0; load average за 1 хв |
| `pi_mem_used_percent`, `pi_disk_used_percent` | зайнята пам'ять (без кешу) і коренева ФС, % |
| `pi_throttled` | прапорці `get_throttled` як число (0 — усе добре) |
| `pi_undervoltage`, `pi_undervoltage_seen` | просідання живлення зараз / було з моменту завантаження |
| `pi_wifi_rssi` | рівень сигналу `wlan0`, дБм |
| `pi_uptime` | секунд з завантаження Pi |

`pi_throttled` береться з sysfs, а на старих ядрах — з `vcgencmd get_throttled` (користувач має бути в групі `video`, на Pi OS це так).
Вимкнути стан Pi: `robot_mqtt_pi_stats: false` (`--mqtt-no-pi-stats`); інтерфейс Wi-Fi — `robot_mqtt_wifi_iface`.
Коли танк стоїть (усі швидкості 0) понад 10 с, телеметрія (і STM32, і Pi — це одне повідомлення) йде в 10 разів рідше (раз на 10 с).
Щойно в статусі видно рух або клієнт надіслав `M`, міст одразу опитує й повертається до інтервалу 1 с.
Поки брокер недоступний, повідомлення не накопичуються (застаріла телеметрія не потрібна), а paho перепідключається сам.

Моніторинг у Zabbix 7.0 / 8.0 (агент 2, тригери, дашборд): [`monitoring/zabbix`](../monitoring/zabbix/README.md).

Ansible (`group_vars`/`host_vars`, пароль — в ansible-vault):

| Змінна | Типово | Що робить |
|---|---|---|
| `robot_mqtt_enabled` | `false` | увімкнути телеметрію |
| `robot_mqtt_host` | `""` | брокер (обов'язково) |
| `robot_mqtt_port` | `0` | `0` = 1883, з TLS 8883 |
| `robot_mqtt_username` / `robot_mqtt_password` | `""` | логін і пароль |
| `robot_mqtt_topic` | `wall-e` | префікс топіків |
| `robot_mqtt_client_id` | `""` | `""` = `wall-e-bridge-<hostname>` |
| `robot_mqtt_interval` | `1.0` | секунд між повідомленнями (≥ 0.2) |
| `robot_mqtt_idle_after`, `robot_mqtt_idle_factor` | `10`, `10` | якщо танк стоїть стільки секунд, інтервал множиться на цей коефіцієнт (`1` — вимкнути) |
| `robot_mqtt_pi_stats`, `robot_mqtt_wifi_iface` | `true`, `wlan0` | додавати поля `pi_*`; інтерфейс для `pi_wifi_rssi` |
| `robot_mqtt_tls`, `robot_mqtt_ca` | `false`, `""` | TLS і свій CA (`""` = системні) |
| `robot_mqtt_qos`, `robot_mqtt_retain` | `0`, `false` | QoS телеметрії й подій; retain останньої телеметрії |

Роль пише їх у `/etc/wall-e/bridge.env` (root, `0600`), сервіс читає його через `EnvironmentFile`.
Вручну: ті самі змінні `ROBOT_MQTT_*` в оточенні або ключі `--mqtt-host`, `--mqtt-port`, `--mqtt-user`,
`--mqtt-password-file`, `--mqtt-topic`, `--mqtt-interval`, `--mqtt-idle-after`, `--mqtt-idle-factor`, `--mqtt-no-pi-stats`, `--mqtt-wifi-iface`, `--mqtt-tls`, `--mqtt-ca`, `--mqtt-qos`, `--mqtt-retain`
(`robot-tank-bridge --help`). Пароль — лише через `ROBOT_MQTT_PASSWORD` або файл, не в командному рядку.

```bash
mosquitto_sub -h <broker> -u <user> -P <pass> -t 'wall-e/#' -v
```

### Як телеметрія ділить UART з клієнтом

Прошивка відповідає на кожен непорожній рядок рівно одним рядком і по черзі, тому міст вставляє
свої `Q`/`B` між рядками клієнта (ніколи посеред недописаного рядка) і за чергою відправників
віддає кожну відповідь тому, хто питав. Клієнт бачить лише свої відповіді та всі `EV ...`.

`Q` і `B`, як і будь-яка коректна команда, скидають таймер failsafe. Щоб опитування не тримало танк
на ходу, коли GUI «тихо» зник, міст, поки клієнт підключений, опитує лише якщо:

* клієнт надсилав команду за останні 0.5 с (він живий; failsafe відсувається щонайбільше на 0.5 с), або
* за останнім статусом танк стоїть (усі швидкості 0) і клієнт відтоді нічого не надсилав.

Інакше опитування контролера ставиться на паузу (у журналі `controller polls paused`; повідомлення
йдуть далі з `mcu_online: false` і станом Pi), failsafe спрацьовує як раніше,
а опитування відновлюється, коли клієнт оживе або відключиться (міст надішле `S`).
GUI шле `M` кожні 150 мс під час руху й опитує `Q` у спокої, тож з ним пауз немає.

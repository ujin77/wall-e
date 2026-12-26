# Zabbix: моніторинг телеметрії Wall-e

Шаблон **Wall-e by MQTT** для **Zabbix 8.0 і новіших** читає MQTT-телеметрію мосту (`robot-tank-bridge`, див.
[`docs/network.md`](../../docs/network.md#mqtt-телеметрія)) через Zabbix agent 2 і дає елементи даних,
тригери, графіки й дашборд.

| Файл | Для чого |
|---|---|
| [`wall-e_mqtt_zbx80.yaml`](wall-e_mqtt_zbx80.yaml) | шаблон для імпорту (Zabbix 8.0+) |
| [`generate.py`](generate.py) | генератор шаблону: міняй його, а не YAML |

Шаблон перевірений імпортом у Zabbix 8.0 (офіційний Docker-образ) і прогоном з
агентом 2, mosquitto та фейковим мостом на справжньому `MqttSink`: значення приходять, тригери
спрацьовують і знімаються.

## Як це працює

* Агент 2 (плагін MQTT, вбудований) підписується на три топіки і відправляє на сервер кожне
  повідомлення окремим значенням. Тому всі `mqtt.get` — **Zabbix agent (active)**, а інтервал
  оновлення не використовується.
  * `<topic>/telemetry` → «Telemetry: raw JSON» (зберігається 1 год), з нього залежні елементи
    по полях JSON;
  * `<topic>/status` → «Bridge status» (`online` / `offline`, retained, last will);
  * `<topic>/event` → «Firmware events» (`EV BOOT …`, `EV FAILSAFE`, `EV NOFRAM`, `EV NOINA`).
* Поле зі значенням `null` (контролер не опитаний, немає Wi-Fi, немає заміру батареї) не
  записується, а не ламає елемент.
* Незмінні значення відкидаються, але раз на хвилину пишуться все одно (`Discard unchanged with
  heartbeat 1m`): при 1 повідомленні на секунду база не роздувається.

## Встановлення

1. **Агент 2** на будь-якій машині, яка бачить брокер: на сервері Zabbix, на брокері або на самій Pi.
   У `zabbix_agent2.conf` мають бути `ServerActive=<сервер Zabbix>` і `Hostname=<ім'я вузла в Zabbix>`.
2. **Логін до брокера** (якщо потрібен) краще задати в конфігу агента, а не в макросах (ключ з
   паролем видно у веб-інтерфейсі й логах), наприклад у `zabbix_agent2.d/plugins.d/mqtt.conf`:

   ```ini
   Plugins.MQTT.Default.User=zabbix
   Plugins.MQTT.Default.Password=secret
   # for tls://: CA of the broker
   # Plugins.MQTT.Default.TLSCAFile=/etc/zabbix/mqtt-ca.crt
   ```

   Порожні `{$WALLE.MQTT.USER}` / `{$WALLE.MQTT.PASSWORD}` означають «взяти з конфігу агента».
3. **Імпорт**: *Data collection → Templates → Import*, файл `wall-e_mqtt_zbx80.yaml`.
4. **Вузол** з `Hostname` агента, прив'язати шаблон, задати макроси:
   * `{$WALLE.MQTT.BROKER}`: `tcp://broker:1883`, `tls://broker:8883` або `ws://broker:port`;
   * `{$WALLE.MQTT.TOPIC}`: префікс мосту (`--mqtt-topic` / `robot_mqtt_topic`, типово `wall-e`).

   Інтерфейс агента вузлу не потрібен: усі перевірки активні.

Перевірка: *Monitoring → Latest data* для вузла. Перші значення з'являються, щойно агент
перечитає список активних перевірок (`RefreshActiveChecks`) і прийде наступне повідомлення.

## Тригери

| Тригер | Умова (макроси) | Важливість |
|---|---|---|
| Bridge is offline | `status` = `offline` (міст вимкнувся або Pi зникла: last will) | Average |
| No telemetry for … | немає `telemetry` довше `{$WALLE.TELEMETRY.NODATA}` = 60s | Average, залежить від «offline» |
| Controller does not answer | `mcu_online` = 0 весь `{$WALLE.MCU.OFFLINE.PERIOD}` = 2m | High, залежить від «No telemetry» |
| Battery low / critically low | напруга весь `{$WALLE.BAT.PERIOD}` = 2m нижче `{$WALLE.BAT.LOW}` = 12.0 / `{$WALLE.BAT.CRIT}` = 11.2 В | Warning / High |
| Battery current is over the measuring range | `battery_over_range` = true за останні 2 хв: струм вищий за межу INA226 (8.19 А із шунтом R010) | Warning |
| Pi temperature is high / overheating | температура 5 хв вище `{$WALLE.PI.TEMP.WARN}` = 75 / `{$WALLE.PI.TEMP.CRIT}` = 80 °C | Warning / High |
| Pi under-voltage | `pi_undervoltage` = true зараз | Average |
| Pi had under-voltage since boot | `pi_undervoltage_seen` (до перезавантаження, закривається вручну) | Info |
| Pi CPU is throttled | `pi_throttled & {$WALLE.PI.THROTTLED.MASK}` (0x2 + 0x4 + 0x8) | Warning |
| Pi CPU utilization is high | CPU 5 хв вище `{$WALLE.PI.CPU.WARN}` = 90 % | Warning |
| Pi memory is low | пам'ять 5 хв вище `{$WALLE.PI.MEM.WARN}` = 90 % | Warning |
| Pi disk usage is high / almost full | `/` вище `{$WALLE.PI.DISK.WARN}` = 85 / `{$WALLE.PI.DISK.CRIT}` = 95 % | Warning / Average |
| Weak Wi-Fi signal | RSSI 5 хв нижче `{$WALLE.WIFI.RSSI.WARN}` = −75 dBm | Warning |
| Pi has been restarted | uptime < 10 хв | Info |
| Controller restarted | подія `EV BOOT` за останні 10 хв | Info |
| FRAM not found | подія `EV NOFRAM` за останні 10 хв | Warning |
| INA226 not found | подія `EV NOINA` за останні 10 хв: напруга і струм не міряються | Warning |
| Failsafe stop while a client was connected | подія `EV FAILSAFE` за останню хвилину, коли клієнт підключений | Warning |

Нюанси:

* **Застарілі дані.** Міст шле телеметрію раз на 1 с, а після 10 с у спокої — раз на 10 с. Тому
  `{$WALLE.TELEMETRY.NODATA}` має бути помітно більшим за 10 с (типово 60s; менше 30s `nodata()`
  не вміє). Якщо міст зник разом із мережею, брокер публікує last will `offline`, і спрацьовує
  тільки «Bridge is offline»: «No telemetry» від нього залежить.
* **Failsafe.** Прапорець `failsafe` у `ST` тримається до наступної `M`, а опитування в спокої
  (раз на 10 с) повільніші за таймаут прошивки, тож у спокої без клієнта `failsafe` = 1 — це
  нормально. Тому тригер дивиться на подію `EV FAILSAFE` при підключеному клієнті: зв'язок із
  водієм обірвався під час руху.
* **Батарея.** LiFePO4 4S більшу частину розряду тримає 13.0–13.3 В, під навантаженням напруга
  просідає, тому умова — «весь період нижче порогу» (`max()` за `{$WALLE.BAT.PERIOD}`).
  Пороги збігаються з LOW / CRIT прошивки.
* Тригери «тримається вище/нижче N хвилин» побудовані на `min()` / `max()`, а не на `avg()`:
  через відкидання повторів середнє по збережених значеннях було б викривлене.

Значення порогів можна перевизначити макросами на вузлі.

## Дашборд

**Wall-e → Overview**: стан мосту й контролера, батарея, температура Pi, Wi-Fi, uptime;
графіки батареї (напруга і струм), швидкостей моторів, температури й частоти CPU, CPU й load, пам'яті й диска,
Wi-Fi; журнал подій прошивки. Відкривається з вузла: *Monitoring → Hosts → Dashboards*.
Ті самі графіки є і класичними графіками шаблону (*Monitoring → Hosts → Graphs*).

![Дашборд Wall-e у Zabbix 8.0 (тестові дані)](dashboard.png)

## Зміни шаблону

Шаблон описаний у [`generate.py`](generate.py), YAML для імпорту генерується з нього:

```sh
pip install pyyaml
python3 monitoring/zabbix/generate.py
```

UUID обчислюються з назв, тож повторна генерація дає стабільний diff. Перейменування елемента,
тригера чи графіка дає новий UUID: при повторному імпорті Zabbix вважатиме його новим об'єктом
(старий прибере опція *Delete missing* під час імпорту).

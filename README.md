# wall-e

Гусенична платформа: 2× GB37-3540 (12 В), 2× BTS7960, моторами керує STM32F103 (Blue Pill),
Raspberry Pi — «мозок», зв'язок з Pi по UART (USART1 Blue Pill, 115200 8N1). Живлення — LiFePO4 4S, напругу і струм батареї міряє INA226.

## Структура

| Шлях | Що там |
|---|---|
| `stm32f103/` | прошивка Blue Pill (PWM 20 кГц, OLED): PlatformIO/CLion або Arduino IDE, див. README там |
| `test/stm32_oled_test/` | тест плати STM32 + OLED |
| `pi/` | Python-пакет `robot_pi`: клієнт протоколу, CLI `robot-tank`, мережевий міст `robot-tank-bridge`, відео з камери `robot-tank-camera`, десктопний GUI `wall-e-gui` |
| `docs/protocol.md` | протокол контролер ↔ Pi, калібрування |
| `docs/network.md` | керування з Mac через Wi-Fi: міст на Pi, mDNS, безпека |
| `docs/camera.md` | камера Raspberry Pi: підключення, живе відео в GUI, налаштування |
| `ansible/` | підготовка Pi: пакети, UART, udev `/dev/ttyTank`, venv з `robot_pi`, сервіси мосту `wall-e-bridge` і камери `wall-e-camera` |
| `.github/workflows/ci.yml` | збірка прошивки, ruff + pytest, тест GUI на Linux, syntax-check Ansible |
| `.github/workflows/gui-macos.yml` | тест GUI на macOS, лише ручний запуск (Actions → GUI on macOS → Run workflow) |

## Швидкий старт

**Прошивка** — `cd stm32f103 && pio run -t upload` (ST-Link), або відкрий проєкт у CLion,
або `stm32f103/stm32f103.ino` в Arduino IDE. Налаштування — у [`stm32f103/README.md`](stm32f103/README.md).

**Pi (вручну):**

```bash
cd pi
python3 -m venv .venv && . .venv/bin/activate
pip install -e ".[dev]"
robot-tank --port /dev/serial0 version
robot-tank status
robot-tank move 300 300 --hold 2
```

**Десктоп (macOS, також Linux/Windows) — GUI для керування й перевірки протоколу:**

```bash
cd pi
python3 -m venv .venv && . .venv/bin/activate
pip install -e ".[gui]"
wall-e-gui            # або: python -m robot_pi.gui
```

* Через Wi-Fi (танк зібраний, Pi з'єднана з Blue Pill): на Pi працює міст `wall-e-bridge` (ставить Ansible),
  GUI сам знаходить його через mDNS — у списку портів пункт «Wi-Fi: wall-e (…)». Або впиши адресу:
  `wall-e.local`, `192.168.1.50:5555`, `tcp://host:port`. Останню мережеву адресу GUI запам'ятовує. Деталі — [`docs/network.md`](docs/network.md).
* Напряму: USB-UART адаптер (3.3 В) до PA9/PA10. Порт обирається зі списку
  (на macOS лише `/dev/cu.*`; поширені адаптери CH340/CP210x/FT232/PL2303 позначені ★), можна вписати шлях вручну. Пункт «Симулятор» — спробувати без заліза.
* Керування: джойстик мишею (ліво й право інвертовано, клавіші — ні), клавіші W/A/S/D або стрілки (з будь-якою розкладкою), вкладка «Гусениці»
  з окремими повзунками; «Макс. швидкість» обмежує все. `Esc` — `S`, пробіл — `X`.
  Поки рух ненульовий, `M` повторюється кожні 150 мс як keepalive; при втраті фокусу вікна танк зупиняється.
* Компас під телеметрією: північ угорі, стрілка показує, куди дивиться перед танка. Лише для довідки, на керування не впливає.
  Кнопка «Зміщення компаса» додає градуси до курсу лише в програмі (напр. 180) і запам'ятовує їх; `H OFS` на танку не змінюється.
* «Відео» — живе зображення з камери танка (сервіс `wall-e-camera` на Pi), вмикається саме після підключення через Wi-Fi.
  Деталі — [`docs/camera.md`](docs/camera.md).
* «Команди протоколу» — кожна команда з `docs/protocol.md` з полями аргументів і відповіддю;
  внизу журнал обміну і поле для довільного рядка (з історією ↑/↓, без локальної перевірки довжини — видно `ERR LEN`).
* «Самоперевірка» проганяє всі команди та коди помилок, не рушаючи танк і не змінюючи налаштувань
  (A/D/T надсилаються з поточними значеннями з `C`; `B CAL`/`B RST` не чіпаються).
* Опитування `Q`/`H`/`B` скидає таймер failsafe — щоб перевірити `T`, зніми «Опитувати статус».

**Pi (Ansible):**

```bash
cd ansible
cp inventory.example.ini inventory.ini   # вкажи адресу Pi
ansible-playbook site.yml
```

Після цього контролер доступний як `/dev/ttyTank`, а CLI — у `~/.venvs/robotank/bin/robot-tank`.
Роль також ставить і запускає міст `wall-e-bridge` (TCP 5555) з mDNS-оголошенням для GUI;
вимкнути — `robot_bridge_enabled: false`. Так само ставиться відео з камери `wall-e-camera` (HTTP 5556), вимкнути — `robot_camera_enabled: false`. Міст може публікувати телеметрію (статус і батарея, раз на секунду)
на MQTT-брокер: `robot_mqtt_enabled: true` + `robot_mqtt_host`, див. [`docs/network.md`](docs/network.md#mqtt-телеметрія). Плейбук можна запускати й на самій Pi (`connection: local`).

Зв'язок з контролером — змінна `robot_uart`:

* `gpio` (типово) — UART самої Pi: GPIO14 TXD (пін 8) → PA10, GPIO15 RXD (пін 10) ← PA9, спільна GND.
  Роль вмикає `enable_uart=1` і `dtoverlay=disable-bt` у `config.txt`, прибирає серійну консоль з `cmdline.txt`,
  а `/dev/ttyTank` вказує на `ttyAMA0`. Після першого прогону Pi треба перезавантажити (або `-e robot_uart_reboot=true`).
  На Pi 5 Bluetooth заважати не буде: можна поставити `robot_uart_disable_bt: false`.
* `usb` — USB-UART адаптер, VID/PID у `robot_uart_usb_id` (типово CH340 `1a86:7523`).

## Розробка

* Зміни — у гілці, злиття в `main` через PR; CI має бути зеленим.
* `cd pi && ruff check . && ruff format . && pytest`

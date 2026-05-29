# Звіт з виконання домашнього завдання 1.5  
## PID, iLQR та MPC (керування дроном)

**Проєкт:** `Assignment_1.5`  
**Дата:** 28.05.2026  
**Середовище:** macOS, Python 3.12, pygame 2.6.1  

---

## 1. Мета роботи

Реалізувати три підходи до керування квадрокоптером у симуляції «збиття кульок»:

1. **PID** — безмодельний каскадний регулятор  
2. **iLQR** — модельний оптимальний регулятор (ітераційний LQR)  
3. **iLQR + MPC** — той самий iLQR, але з переплануванням на кожному кроці  

Порівняти ефективність методів за кількістю зібраних цілей за обмежений час.

---

## 2. Підготовка середовища

### 2.1. Встановлення

```bash
cd Assignment_1.5
pip install -e .
```

Встановлено залежності: `numpy`, `pygame`, `numba`, `scipy`.

### 2.2. Перевірка запуску гри

```bash
cd Assignment_1.5
pip install -e .
python task/balloon.py --human
```

Керування: **W/S** — тяга, **A/D** — нахил.

![Рис. 1. Ручне керування дроном (режим --human)](screenshots/1.png)

---

## 3. Виконані кроки реалізації

### 3.1. Файл `task/pid_player.py`

| Компонент | Що зроблено |
|-----------|------------|
| `class PID` | Ініціалізація `integral`, `prev_error`; обчислення виходу P·e + I·∫e + D·de/dt з обмеженням (saturation) |
| `class PIDPlayer` | Два PID-каскади згідно з README |

**Каскад 1 (вертикаль):**
```
(y_target - y_drone) → y_pid → y_speed_setpoint
(y_speed - y_speed_setpoint) → y_speed_pid → T_sum (thrust_0)
```

**Каскад 2 (горизонталь):**
```
(x_drone - x_target) → x_pid → angle_setpoint
(angle - angle_setpoint) → angle_pid → T_diff (thrust_1)
```

Мотори: `T_left = T_right = mean + thrust_0·amplitude ± thrust_1·diff_amplitude`.

Параметри P, I, D залишено з шаблону завдання (можна доналаштовувати).

### 3.2. Файл `task/ilqr_player.py`

| Функція | Що зроблено |
|---------|------------|
| `rollout` | Просування динаміки `x_{n+1} = f(x_n, u_n)`, накопичення stage-cost + terminal cost |
| `backward_pass` | Обчислення Q-функції (Q_x, Q_u, Q_xx, Q_ux, Q_uu), gains k, K, оновлення V_x, V_xx |
| `forward_pass` | Line search: `u_new = u + αk + K(x_new - x)`, перерахунок траєкторії та вартості |
| `iLQRPlayer.act` | Якщо `use_mpc=True` → `update_plan = True` на кожному кроці (виконується лише перша дія плану) |

### 3.3. Файли без змін

`balloon.py`, `dynamics.py`, `cost.py`, `player.py`, `human_player.py` — не редагувались.

---

## 4. Кольори дронів у симуляції

| Колір | Контролер | Прапорець |
|-------|-----------|-----------|
| Червоний | Людина (WASD) | `--human` |
| Жовтий | PID | `--pid` |
| Синій | iLQR | `--ilqr` |
| Зелений | iLQR + MPC | `--mpc` |

---

## 5. Тестові запуски

Усі тести: з кореня `Assignment_1.5` (`pip install -e .`), команда `python task/balloon.py ...`, seed `0x42`, тривалість раунду **100 с** ігрового часу.

### 5.1. Окремі режими (`--fast`)

Швидкий режим (600 FPS симуляції, без візуального очікування).

| № | Команда | Результат | Еталон README |
|---|---------|-----------|---------------|
| 1 | `python balloon.py --pid --fast` | **PID: 32** | 32 |
| 2 | `python balloon.py --ilqr --fast` | **iLQR: 75** | 75 |
| 3 | `python balloon.py --mpc --fast` | **iLQR_MPC: 92** | 92 |

### 5.2. Порівняння всіх методів разом

```bash
python balloon.py --mpc --ilqr --pid --fast
```

| Контролер | Балони |
|-----------|--------|
| PID | 32 |
| iLQR | 75 |
| iLQR_MPC | 92 |
| **Переможець** | **iLQR_MPC** |

### 5.3. Візуальний запуск (повільний режим)

```bash
python balloon.py --mpc --ilqr --pid
```

Три дрони одночасно на одному полі (~104 с реального часу).  
Результат збігся з `--fast`: 32 / 75 / 92.

![Рис. 3. Три дрони під час гри (PID, iLQR, iLQR+MPC)](screenshots/3.png)

![Рис. 4. Фінальні бали трьох дронів у терміналі (`--mpc --ilqr --pid`)](screenshots/5.png)

### 5.4. Окремі візуальні режими

Окремі запуски `--pid`, `--ilqr`, `--mpc` для скріншотів не виконувались.

### 5.5. Експеримент із розбіжністю моделі (`--mass 2.0`)

Модель iLQR використовує `mass=1.0`, а симуляція — `mass=2.0`.

```bash
python balloon.py --mpc --ilqr --fast --mass 2.0
```

| Контролер | Балони | Інтерпретація |
|-----------|--------|---------------|
| iLQR (синій) | **0** | Відкритий план за невірною моделлю — «немає сили», не долітає |
| iLQR_MPC (зелений) | **72** | Перепланування кожен крок компенсує помилку моделі |

```bash
python balloon.py --ilqr --fast --mass 2.0
```
→ лише iLQR: **0** балонів.

![Рис. 8. Порівняння iLQR та iLQR+MPC при mass=2.0](screenshots/8.png)

![Рис. 9. Лише iLQR при mass=2.0 (0 балонів)](screenshots/9.png)

**Сенс спостереження:** без MPC iLQR виконує попередньо обчислений горизонт (до 20 кроків) і не встигає адаптуватись; MPC щокроку перераховує план і застосовує лише першу дію — це і є навмисна демонстрація з README.

---

## 6. Відповідність вимогам завдання

| Вимога | Статус |
|--------|--------|
| `PID` + `PIDPlayer` | ✅ |
| `rollout`, `backward_pass`, `forward_pass` | ✅ |
| Логіка `use_mpc` в `iLQRPlayer.act` | ✅ |
| Бали при стандартній масі | ✅ збігаються з README |
| Поведінка при `--mass 2.0` | ✅ відповідає опису в README |

У коді не залишилось заглушок `YOUR CODE HERE` у файлах студента.

---

## 7. Висновки

1. **PID** — найпростіший, без моделі динаміки; результат помірний (32), але стабільний при `mass=1.0`.  
2. **iLQR** — значно кращий рахунок (75) завдяки оптимізації за моделлю, але чутливий до помилки моделі та відкритого виконання плану.  
3. **iLQR+MPC** — найкращий результат (92); перепланування знімає накопичення похибки між моделлю та реальністю.  
4. Експеримент `--mass 2.0` наочно показує, чому MPC потрібен: синій дрон «без сили» — очікувана поведінка, а не збій програми.

---

## 8. Команди для повторного запуску

```bash
cd Assignment_1.5
pip install -e .

# Швидкі тести
python task/balloon.py --pid --fast
python task/balloon.py --ilqr --fast
python task/balloon.py --mpc --fast
python task/balloon.py --mpc --ilqr --pid --fast

# Візуально
python task/balloon.py --human
python task/balloon.py --mpc --ilqr --pid
python task/balloon.py --mpc --ilqr --fast --mass 2.0
python task/balloon.py --ilqr --fast --mass 2.0
```

---

## Додаток: структура змін у коді

**`pid_player.py`:** ~25 рядків у `PID.__init__`, `PID.compute`, `PIDPlayer.act`.  

**`ilqr_player.py`:** цикли в `rollout` (4 рядки), `forward_pass` (5 рядків), `backward_pass` (Q та V, ~10 рядків), MPC-прапорець (2 рядки).

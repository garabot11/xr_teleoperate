# Переменные управления Dex3 через Meta Quest 3

Этот файл описывает переменные, добавленные и используемые в подсистеме управления кистями Unitree Dex3-1 с помощью контроллеров Meta Quest 3. Основные исходники:

- `teleop/teleop_hand_and_arm.py` — запуск программы и передача данных;
- `teleop/robot_control/robot_hand_unitree.py` — преобразование входов и управление Dex3;
- `teleop/utils/controller_televuer.py` — проверка WebXR-событий;
- `tests/test_dex3_meta_quest_controller.py` — автоматические тесты.

## 1. Поток данных

```text
Meta Quest 3
    ↓ WebXR CONTROLLER_MOVE
ControllerFreshnessTeleVuer
    ↓ TeleData + timestamp
teleop_hand_and_arm.py
    ↓ четыре аналоговых значения
Dex3_1_Controller_MetaQuest3
    ↓ целевые углы 7 + 7
DDS rt/dex3/left/cmd и rt/dex3/right/cmd
    ↓
левая и правая кисти Dex3
```

## 2. Порядок моторов Dex3

Все массивы одной кисти содержат семь элементов в следующем порядке:

| Индекс | Сустав | Назначение |
| ---: | --- | --- |
| 0 | `thumb0` | Отведение большого пальца в сторону указательного или среднего пальца |
| 1 | `thumb1` | Основное противопоставление большого пальца |
| 2 | `thumb2` | Дополнительное сгибание большого пальца |
| 3 | `middle0` | Первый сустав среднего пальца |
| 4 | `middle1` | Второй сустав среднего пальца |
| 5 | `index0` | Первый сустав указательного пальца |
| 6 | `index1` | Второй сустав указательного пальца |

Порядок одинаков для левой и правой кистей. Знаки углов зеркальны: сгибание пальцев слева преимущественно отрицательное, справа — положительное.

## 3. Глобальные константы DDS и Dex3

Файл: `teleop/robot_control/robot_hand_unitree.py`.

| Переменная | Тип/значение | Назначение |
| --- | --- | --- |
| `Dex3_Num_Motors` | `int`, `7` | Количество приводов в одной кисти Dex3 |
| `kTopicDex3LeftCommand` | `str` | DDS-топик команд левой кисти: `rt/dex3/left/cmd` |
| `kTopicDex3RightCommand` | `str` | DDS-топик команд правой кисти: `rt/dex3/right/cmd` |
| `kTopicDex3LeftState` | `str` | DDS-топик состояния левой кисти: `rt/dex3/left/state` |
| `kTopicDex3RightState` | `str` | DDS-топик состояния правой кисти: `rt/dex3/right/state` |
| `DEX3_LEFT_Q_MIN` | `numpy.ndarray(7)` | Минимальные углы суставов левой кисти в радианах |
| `DEX3_LEFT_Q_MAX` | `numpy.ndarray(7)` | Максимальные углы суставов левой кисти в радианах |
| `DEX3_RIGHT_Q_MIN` | `numpy.ndarray(7)` | Минимальные углы суставов правой кисти в радианах |
| `DEX3_RIGHT_Q_MAX` | `numpy.ndarray(7)` | Максимальные углы суставов правой кисти в радианах |

Границы взяты из локальных URDF-файлов Dex3 и используются перед каждой публикацией команды.

## 4. Константы класса `Dex3_1_Controller_MetaQuest3`

| Переменная | Значение | Назначение |
| --- | ---: | --- |
| `DEFAULT_MAX_JOINT_SPEED` | `2.0` рад/с | Максимальная скорость изменения целевого угла |
| `MAX_CONTROL_DT` | `0.1` с | Верхняя граница интервала, учитываемого ограничителем скорости |
| `THUMB_STEERING_RANGE` | `0.35` рад | Максимальный поворот `thumb0` между указательным и средним пальцами |
| `THUMB_OPPOSITION` | `0.85` рад | Максимальный угол основного противопоставления `thumb1` |
| `THUMB_FLEXION_RANGE` | `0.10` рад | Дополнительное сгибание `thumb2` |
| `FINGER_PROXIMAL_RANGE` | `0.80` рад | Амплитуда первого сустава указательного/среднего пальца |
| `FINGER_DISTAL_RANGE` | `0.90` рад | Амплитуда второго сустава указательного/среднего пальца |

## 5. Аргументы конструктора контроллера

| Переменная | Тип | Назначение |
| --- | --- | --- |
| `left_trigger_in` | `multiprocessing.Value('d')` | Курок левого Touch-контроллера; `10.0` отпущен, `0.0` нажат полностью |
| `left_squeeze_in` | `multiprocessing.Value('d')` | Левый боковой grip; диапазон `0.0…1.0` |
| `right_trigger_in` | `multiprocessing.Value('d')` | Курок правого контроллера; диапазон `10.0…0.0` |
| `right_squeeze_in` | `multiprocessing.Value('d')` | Правый боковой grip; диапазон `0.0…1.0` |
| `dual_hand_data_lock` | `multiprocessing.Lock` | Защищает одновременную запись состояния и команды обеих кистей |
| `dual_hand_state_array_out` | `multiprocessing.Array(14)` | Измеренные углы: 7 левых, затем 7 правых |
| `dual_hand_action_array_out` | `multiprocessing.Array(14)` | Отправленные целевые углы: 7 левых, затем 7 правых |
| `fps` | `float`, по умолчанию `100.0` | Частота потока управления кистями |
| `simulation_mode` | `bool` | Признак симуляции; сохраняется для информации и совместимости контроллеров |
| `xr_motion_data_ready_in` | `multiprocessing.Value('b')` | Показывает, что хотя бы одно XR-событие было получено |
| `max_joint_speed` | `float` | Ограничение скорости изменения команды в рад/с |
| `controller_input_data_lock` | `multiprocessing.Lock` | Объединяет четыре аналоговых входа и timestamp в один согласованный снимок |
| `controller_input_timestamp_in` | `multiprocessing.Value('d')` | Время исходного WebXR-события по `time.monotonic()` |
| `input_timeout` | `float`, `0.5` с | Максимально допустимый возраст XR-входа |
| `state_timeout` | `float`, `0.5` с | Максимально допустимый возраст DDS-состояния кистей |
| `dds_timeout` | `float`, `5.0` с | Время ожидания первых DDS-сообщений при запуске |
| `max_tracking_error` | `float`, `0.25` рад | Максимальное допустимое расхождение команды и измеренного положения |

## 6. Поля объекта контроллера

### Настройки

| Переменная | Назначение |
| --- | --- |
| `self.fps` | Сохранённая частота управления |
| `self.simulation_mode` | Сохранённый режим симуляции |
| `self.max_joint_speed` | Сохранённое ограничение скорости |
| `self.input_timeout` | Тайм-аут входных данных Quest |
| `self.state_timeout` | Тайм-аут DDS-состояния |
| `self.max_tracking_error` | Допустимое рассогласование привода |
| `self.controller_input_data_lock` | Lock входного снимка контроллеров |
| `self.controller_input_timestamp_in` | Разделяемая метка времени входного снимка |

### Синхронизация и состояние выполнения

| Переменная | Тип | Назначение |
| --- | --- | --- |
| `self._stop_event` | `threading.Event` | Запрос остановки фоновых потоков |
| `self._hand_state_ready` | `threading.Event` | Обе кисти хотя бы один раз прислали валидное состояние |
| `self._error_lock` | `threading.Lock` | Защищает поля фоновых ошибок |
| `self._publish_lock` | `threading.Lock` | Не допускает одновременную обычную и аварийную DDS-публикацию |
| `self._left_state_timestamp` | `float` | Время последнего валидного состояния левой кисти |
| `self._right_state_timestamp` | `float` | Время последнего валидного состояния правой кисти |
| `self._subscriber_error` | `Exception/None` | Ошибка потока чтения DDS |
| `self._control_error` | `Exception/None` | Ошибка управляющего потока |
| `self._disable_error` | `Exception/None` | Ошибка отправки timeout-команд |
| `self._motors_disabled` | `threading.Event` | Обе timeout-команды успешно опубликованы |
| `self._closed` | `bool` | Контроллер полностью закрыт |
| `self.subscribe_state_thread` | `threading.Thread` | Поток чтения состояний обеих кистей |
| `self.hand_control_thread` | `threading.Thread` | Поток расчёта и публикации команд |

### DDS-объекты и буферы

| Переменная | Назначение |
| --- | --- |
| `self.LeftHandCmb_publisher` | Публикует команды левой кисти |
| `self.RightHandCmb_publisher` | Публикует команды правой кисти |
| `self.LeftHandState_subscriber` | Получает состояние левой кисти |
| `self.RightHandState_subscriber` | Получает состояние правой кисти |
| `self.left_hand_state_array` | Последние семь измеренных углов левой кисти |
| `self.right_hand_state_array` | Последние семь измеренных углов правой кисти |
| `self.left_msg` | Повторно используемое DDS-сообщение команды левой кисти |
| `self.right_msg` | Повторно используемое DDS-сообщение команды правой кисти |

## 7. Переменные преобразования контроллеров в углы

| Переменная | Диапазон | Назначение |
| --- | --- | --- |
| `trigger_value` | обычно `10.0…0.0` | Исходное значение курка из `TeleData` |
| `squeeze_value` | `0.0…1.0` | Исходное значение grip |
| `index_amount` | `0.0…1.0` | Нормализованное сгибание указательного пальца: `(10-trigger)/10` |
| `middle_amount` | `0.0…1.0` | Нормализованное сгибание среднего пальца |
| `thumb_amount` | `0.0…1.0` | Максимум `index_amount` и `middle_amount`; сила противопоставления большого пальца |
| `thumb_steering` | `-0.35…0.35` рад | Направляет большой палец к активному пальцу |
| `mirror` | `1.0` слева, `-1.0` справа | Зеркалирует суставы большого пальца |
| `flexion` | `-1.0` слева, `1.0` справа | Зеркалирует сгибание указательного и среднего пальцев |
| `target` | `numpy.ndarray(7)` | Итоговая цель одной кисти до/после ограничения URDF |
| `left_target` | `numpy.ndarray(7)` | Целевые углы левой кисти |
| `right_target` | `numpy.ndarray(7)` | Целевые углы правой кисти |

Формулы:

```python
index_amount = clip((10.0 - trigger_value) / 10.0, 0.0, 1.0)
middle_amount = clip(squeeze_value, 0.0, 1.0)
thumb_amount = max(index_amount, middle_amount)
thumb_steering = 0.35 * (middle_amount - index_amount)
```

## 8. Переменные безопасности и ограничения команды

| Переменная | Назначение |
| --- | --- |
| `current` | Цель, опубликованная в предыдущем цикле |
| `desired` | Новая цель, рассчитанная из контроллеров |
| `measured` | Фактическое положение суставов из DDS |
| `max_delta` | Максимально разрешённое изменение за текущий цикл: `max_joint_speed * dt` |
| `q_min` / `q_max` | Нижние и верхние границы URDF |
| `tracking_min` / `tracking_max` | Допустимое окно вокруг измеренного положения |
| `reachable_min` / `reachable_max` | Диапазон, достижимый из прошлой команды с учётом ограничения скорости |
| `step` | Ограниченная разность между новой и предыдущей целью |
| `limited` | Итоговая безопасная команда |
| `fallback` | Запасной вектор при `NaN` или `Inf` в состоянии |
| `safe_value` | Вектор после замены нечисловых значений |

Если окно скорости и окно допустимого рассогласования не пересекаются, контроллер прекращает управление и отправляет timeout-команды вместо резкого движения.

## 9. Переменные цикла управления

| Переменная | Назначение |
| --- | --- |
| `left_q_target` / `right_q_target` | Текущие публикуемые цели кистей |
| `left_state` / `right_state` | Измеренные углы кистей |
| `left_state_timestamp` / `right_state_timestamp` | Метки времени измерений |
| `left_trigger_value` / `right_trigger_value` | Снимок курков текущего цикла |
| `left_squeeze_value` / `right_squeeze_value` | Снимок grip текущего цикла |
| `controller_timestamp` | Метка времени этого же входного снимка |
| `cycle_start` | Время начала текущего цикла |
| `last_cycle_time` | Время начала предыдущего цикла |
| `dt` | Фактический интервал между циклами, ограниченный `MAX_CONTROL_DT` |
| `xr_motion_data_ready` | Было ли получено хотя бы одно XR-событие |
| `controller_input_fresh` | Не устарел ли снимок Quest |
| `state_is_fresh` | Свежи ли состояния обеих кистей |
| `input_is_fresh` | Общий итог готовности XR-входа |
| `input_was_fresh` | Состояние свежести на прошлом цикле; используется для журналирования переходов |
| `left_desired` / `right_desired` | Цели, рассчитанные непосредственно из контроллеров |
| `state_data` | Объединённые измерения 7 + 7 для записи |
| `action_data` | Объединённые команды 7 + 7 для записи |
| `elapsed` | Время выполнения текущей итерации |

## 10. Переменные DDS-команд

Каждый элемент `motor_cmd` содержит:

| Поле | Назначение |
| --- | --- |
| `mode` | RIS-режим: номер мотора, статус и бит timeout |
| `q` | Целевой угол сустава |
| `dq` | Целевая скорость; используется `0.0` |
| `tau` | Целевой момент; используется `0.0` |
| `kp` | Коэффициент позиционного регулятора; `1.5` при работе, `0.0` при отключении |
| `kd` | Коэффициент демпфирования; `0.2` при работе, `0.0` при отключении |

В `_RIS_Mode`:

| Переменная | Назначение |
| --- | --- |
| `id` | Номер мотора в младших четырёх битах |
| `status` | Статус команды в следующих трёх битах |
| `timeout` | Старший бит; `1` отключает моторную команду |
| `motor_mode` | Упакованное восьмибитное значение режима |

Переменные `left_disable` и `right_disable` содержат сообщения штатного отключения. `left_done` и `right_done` показывают, для какой кисти команда уже успешно отправлена. `last_errors` хранит ошибки последней попытки, а `retries` и `retry_interval` задают количество попыток и паузу между ними.

## 11. Переменные в `teleop_hand_and_arm.py`

| Переменная | Назначение |
| --- | --- |
| `CONTROLLER_INPUT_TIMEOUT` | Общий тайм-аут входного снимка, `0.5` секунды |
| `left_gripper_trigger_in` | Разделяемое значение левого курка |
| `left_gripper_squeeze_in` | Разделяемое значение левого grip |
| `right_gripper_trigger_in` | Разделяемое значение правого курка |
| `right_gripper_squeeze_in` | Разделяемое значение правого grip |
| `controller_input_data_lock` | Делает копирование четырёх входов и timestamp атомарным |
| `controller_input_timestamp` | Timestamp снимка, который реально скопировал главный цикл |
| `dual_hand_data_lock` | Защищает выходные массивы состояния и команды |
| `dual_hand_state_array` | Состояние обеих кистей, 14 чисел |
| `dual_hand_action_array` | Команда обеих кистей, 14 чисел |
| `hand_ctrl` | Экземпляр `Dex3_1_Controller_MetaQuest3` |
| `tele_data` | Единый снимок данных XR из TeleVuer |
| `raw_controller_timestamp` | Время последнего валидного события непосредственно из WebXR-процесса |
| `controller_input_is_fresh` | Можно ли использовать текущие кнопки и стики |
| `applied_body_action` | Реально отправленная команда корпуса `[vx, vy, vyaw]` |
| `damping_requested` | В текущем цикле запрошен режим демпфирования вместо движения |
| `left_ee_state` / `right_ee_state` | По семь измеренных значений кистей для записи |
| `left_hand_action` / `right_hand_action` | По семь команд кистей для записи |

## 12. Поля `TeleData`, используемые новым режимом

| Поле | Тип/диапазон | Назначение |
| --- | --- | --- |
| `motion_data_ready` | `bool` | Хотя бы одно событие движения было получено |
| `left_ctrl_triggerValue` | `float`, `10→0` | Аналоговое положение левого курка |
| `right_ctrl_triggerValue` | `float`, `10→0` | Аналоговое положение правого курка |
| `left_ctrl_squeezeValue` | `float`, `0→1` | Аналоговое положение левого grip |
| `right_ctrl_squeezeValue` | `float`, `0→1` | Аналоговое положение правого grip |
| `left_ctrl_thumbstick` | `bool` | Нажатие левого стика |
| `right_ctrl_thumbstick` | `bool` | Нажатие правого стика |
| `left_ctrl_thumbstickValue` | `numpy.ndarray(2)` | Оси левого стика `[x, y]` |
| `right_ctrl_thumbstickValue` | `numpy.ndarray(2)` | Оси правого стика `[x, y]` |
| `right_ctrl_aButton` | `bool` | Кнопка выхода из телоуправления |

## 13. Переменные `controller_televuer.py`

| Переменная | Назначение |
| --- | --- |
| `controller_event_timestamp_shared` | Разделяемое время последнего валидного `CONTROLLER_MOVE` |
| `event` | Сырое событие WebXR |
| `session` | Сессия Vuer, переданная обработчику |
| `fps` | Частота обработки событий |
| `value` | Словарь `event.value` |
| `left_pose` / `right_pose` | Плоские матрицы поз контроллеров, по 16 чисел |
| `left_state` / `right_state` | Словари кнопок соответствующего контроллера |
| `state` | Текущий словарь при проверке левого и правого контроллеров |
| `trigger` | Проверяемое числовое значение курка |
| `squeeze` | Проверяемое числовое значение grip |
| `thumbstick` | Проверяемый массив двух осей стика |
| `payload_is_valid` | Прошло ли событие проверку формы и конечности чисел |
| `self.tvuer` | Внутренний объект `ControllerFreshnessTeleVuer` |

## 14. Аргументы командной строки, связанные с режимом

| Аргумент | Назначение |
| --- | --- |
| `--input-mode=controller` | Использовать Touch-контроллеры вместо tracking кистей пользователя |
| `--arm=G1_29` | Выбрать руки робота G1 с 29 степенями свободы |
| `--ee=dex3` | Выбрать Dex3 как конечный эффектор |
| `--sim` | Использовать DDS-домен симулятора `1`; без него используется физический домен `0` |
| `--network-interface=<имя>` | Интерфейс CycloneDDS, например `eth0` или `wlo1` |
| `--motion` | Разрешить управление движением корпуса стиками |
| `--record` | Записывать состояния и команды кистей |

## 15. Важное ограничение

Timestamp обнаруживает остановку общего WebXR-потока и зависание главного цикла. Однако используемая версия браузерного клиента Vuer может повторять последний сохранённый кадр при потере только одного Touch-контроллера. На стороне Python такой повтор нельзя надёжно отличить от неподвижно удерживаемого контроллера. Первые проверки необходимо выполнять в симуляторе, сохраняя доступ к клавише `q`.

# Переменные всего программного окружения

Следующие разделы расширяют справочник на окружение всего приложения `xr_teleoperate`: операционную систему, Python/Conda, сеть, DDS, HTTPS, камеры, XR, симулятор, запись и конфигурации ретаргетинга. Встроенные локальные переменные сторонних библиотек `vuer`, `unitree_sdk2py`, `pinocchio`, `dex-retargeting`, `numpy` и Isaac Lab здесь не перечисляются построчно: они не являются настраиваемым интерфейсом этого проекта.

## 16. Переменные окружения операционной системы

| Переменная | Обязательность | Значение | Назначение |
| --- | --- | --- | --- |
| `XR_TELEOP_CERT` | Необязательная | Абсолютный путь к `cert.pem` | Переопределяет расположение HTTPS-сертификата для TeleVuer и TeleImager |
| `XR_TELEOP_KEY` | Необязательная | Абсолютный путь к `key.pem` | Переопределяет расположение закрытого ключа HTTPS |
| `RUST_LOG` | Устанавливается кодом | `error` | Уменьшает объём журналирования библиотеки Rerun |
| `HOME` | Стандартная системная | Домашний каталог пользователя | Используется для поиска `~/.config/xr_teleoperate/cert.pem` и `key.pem` |

Пример настройки сертификата:

```bash
export XR_TELEOP_CERT="/home/gag/xr_teleoperate/teleop/televuer/cert.pem"
export XR_TELEOP_KEY="/home/gag/xr_teleoperate/teleop/televuer/key.pem"
```

Порядок поиска сертификатов:

1. `XR_TELEOP_CERT` и `XR_TELEOP_KEY`;
2. `~/.config/xr_teleoperate/cert.pem` и `key.pem`;
3. сертификаты внутри пакета `teleop/televuer` или `teleop/teleimager`.

Обе переменные должны указываться вместе. Сертификат должен содержать IP компьютера в `subjectAltName`.

## 17. Переменные сертификата `server_ext.cnf`

| Переменная | Значение в текущем файле | Назначение |
| --- | --- | --- |
| `subjectAltName` | `@alt_names` | Подключает список допустимых DNS-имён и IP-адресов |
| `DNS.1` | `localhost` | Разрешает локальное имя `localhost` |
| `IP.1` | `192.168.123.164` | Адрес сервера камер/PC2 в типовой сети Unitree |
| `IP.2` | `192.168.123.106` | Один из адресов компьютера, запускающего TeleVuer |
| `IP.3` | `127.0.0.1` | Разрешает локальное HTTPS-подключение |

Если IP компьютера изменился, нужно изменить `IP.2` и заново выпустить `cert.pem`. Само изменение `.cnf` не изменяет уже существующий сертификат.

## 18. Python- и Conda-окружение

Основное окружение проекта в документации называется `tv`.

| Параметр | Требование/значение | Назначение |
| --- | --- | --- |
| `python` | Рекомендуется Python `3.10` | Общая совместимая версия TeleVuer, TeleImager и dex-retargeting |
| `televuer.requires-python` | `>=3.10` | Минимальная версия TeleVuer |
| `teleimager.requires-python` | `>=3.8,<3.12` | Диапазон TeleImager |
| `dex_retargeting.requires-python` | `>=3.10,<3.13` | Диапазон ретаргетинга |
| `numpy` | `<2.0.0` | Совместимая основная версия NumPy |
| `vuer` | `0.0.60` | WebXR-сервер и браузерный клиент |
| `torch` | `2.3.0` | Используется dex-retargeting |

Основные зависимости TeleVuer:

| Пакет | Назначение |
| --- | --- |
| `numpy` | Матрицы поз, суставные массивы и числовые проверки |
| `opencv-python` | Преобразование и отображение изображений |
| `logging-mp` | Логирование потоков и процессов |
| `vuer[all]` | HTTPS/WebSocket/WebXR-интерфейс |

Основные зависимости TeleImager:

| Пакет | Назначение |
| --- | --- |
| `pyyaml` | Загрузка конфигураций камер |
| `pyzmq` | Передача кадров по ZMQ |
| `aiohttp` | HTTP/WebRTC signaling server |
| `aiortc` | Передача видео по WebRTC |
| `pupil-labs-uvc` | Работа с UVC-камерами |

Основные зависимости ретаргетинга:

| Пакет | Назначение |
| --- | --- |
| `pin` | Кинематическая модель Pinocchio |
| `nlopt` | Численная оптимизация позы пальцев |
| `trimesh` | Работа с геометрией робота |
| `pytransform3d` | Пространственные преобразования |
| `lxml` | Чтение XML/URDF |

## 19. Все параметры запуска `teleop_hand_and_arm.py`

| Аргумент / поле `args` | Тип и значение по умолчанию | Объяснение |
| --- | --- | --- |
| `frequency` / `--frequency` | `float`, `30.0` | Частота главного цикла и записи данных |
| `input_mode` / `--input-mode` | `hand` | Источник управления: `hand` или `controller` |
| `display_mode` / `--display-mode` | `immersive` | Режим XR: `immersive`, `ego` или `pass-through` |
| `arm` / `--arm` | `G1_29` | Тип манипуляторов робота |
| `ee` / `--ee` | `None` | Конечный эффектор: Dex1, Dex3, Inspire или BrainCo |
| `img_server_ip` / `--img-server-ip` | `192.168.123.164` | Адрес сервера TeleImager |
| `network_interface` / `--network-interface` | `None` | Интерфейс CycloneDDS, например `eth0`, `enp3s0` или `wlo1` |
| `motion` / `--motion` | `False` | Разрешает управление корпусом и использует `rt/arm_sdk` |
| `headless` / `--headless` | `False` | Отключает графическую визуализацию записи |
| `sim` / `--sim` | `False` | Включает Isaac Sim и DDS-домен `1` |
| `ipc` / `--ipc` | `False` | Использует IPC-сервер вместо `sshkeyboard` |
| `record` / `--record` | `False` | Включает запись эпизодов |
| `task_dir` / `--task-dir` | `./utils/data/` | Каталог записанных эпизодов |
| `task_name` / `--task-name` | `pick cube` | Имя задачи/каталога записи |
| `task_goal` / `--task-goal` | `pick up cube.` | Цель задачи в JSON-метаданных |
| `task_desc` / `--task-desc` | `task description` | Текстовое описание задачи |
| `task_steps` / `--task-steps` | Пример из шагов | Последовательность действий в метаданных |

## 20. Глобальные переменные конечного автомата

| Переменная | Начальное значение | Изменяется | Назначение |
| --- | ---: | --- | --- |
| `START` | `False` | Клавишей `r`, кнопкой выхода | Разрешает основному циклу начать отправлять команды |
| `STOP` | `False` | Клавишей `q`, кнопкой A, ошибкой | Запускает завершение приложения |
| `READY` | `False` | После инициализации и recorder | Готовность к запуску или новой записи |
| `RECORD_RUNNING` | `False` | Клавишей `s` | Записывается ли текущий эпизод |
| `RECORD_TOGGLE` | `False` | Клавишей `s` и главным циклом | Одноразовый запрос начать/сохранить запись |

Связанные функции:

| Имя | Назначение |
| --- | --- |
| `on_press(key)` | Обрабатывает `r`, `s`, `q` |
| `get_state()` | Возвращает эти флаги IPC-клиенту |
| `publish_reset_category(category, publisher)` | Отправляет симулятору категорию сброса сцены |

## 21. Ресурсы главного приложения

| Переменная | Назначение |
| --- | --- |
| `ipc_server` | Принимает внешние команды запуска/остановки/записи |
| `listen_keyboard_thread` | Фоновое чтение клавиатуры |
| `img_client` | Клиент кадров TeleImager |
| `camera_config` | Конфигурация камер, полученная от сервера или локального YAML |
| `xr_need_local_img` | Нужно ли передавать локальные кадры в TeleVuer |
| `tv_wrapper_class` | Обычный либо freshness-вариант `TeleVuerWrapper` |
| `tv_wrapper` | Источник XR-поз, кнопок и стиков |
| `loco_wrapper` | Клиент движения корпуса при `--motion` |
| `motion_switcher` | Переключатель режима робота без `--motion` |
| `xr_motion_data_ready` | Разделяемый флаг появления XR-данных |
| `arm_ik` | Решатель обратной кинематики выбранного робота |
| `arm_ctrl` | DDS-контроллер манипуляторов |
| `hand_ctrl` | Контроллер двурукой модели Dex3/Inspire/BrainCo |
| `gripper_ctrl` | Контроллер захватов Dex1 |
| `reset_pose_publisher` | DDS-издатель сброса сцены Isaac Sim |
| `sim_state_subscriber` | Получатель полного состояния симуляции |
| `recorder` | Объект `EpisodeWriter` |
| `head_img` | Последний кадр головной камеры |
| `left_wrist_img` | Последний кадр левой запястной камеры |
| `right_wrist_img` | Последний кадр правой запястной камеры |
| `current_lr_arm_q` | Измеренные углы двух манипуляторов |
| `current_lr_arm_dq` | Измеренные скорости двух манипуляторов |
| `sol_q` | Решённые IK-углы манипуляторов |
| `sol_tauff` | Рассчитанный feed-forward момент |
| `time_ik_start` / `time_ik_end` | Измерение времени решения IK |
| `colors` | Цветные изображения одного шага записи |
| `depths` | Карты глубины одного шага записи |
| `states` | Состояния робота одного шага |
| `actions` | Команды робота одного шага |
| `sim_state` | Дополнительное состояние Isaac Sim |
| `start_time` / `current_time` | Время начала/конца главной итерации |
| `time_elapsed` | Продолжительность итерации |
| `sleep_time` | Пауза до следующей итерации |

## 22. DDS-окружение

| Параметр | Физический робот | Симуляция |
| --- | --- | --- |
| DDS domain ID | `0` | `1` |
| Выбор | Без `--sim` | С `--sim` |
| Интерфейс | `args.network_interface` | `args.network_interface` или локальный интерфейс симуляции |

Основные DDS-топики:

| Топик | Назначение |
| --- | --- |
| `rt/lowstate` | Общее состояние суставов робота |
| `rt/lowcmd` | Низкоуровневая команда в debug mode |
| `rt/arm_sdk` | Команда рук при включённом `--motion` |
| `rt/dex3/left/state` | Состояние левой Dex3 |
| `rt/dex3/right/state` | Состояние правой Dex3 |
| `rt/dex3/left/cmd` | Команда левой Dex3 |
| `rt/dex3/right/cmd` | Команда правой Dex3 |
| `rt/dex1/left/state` / `cmd` | Состояние/команда левого Dex1 |
| `rt/dex1/right/state` / `cmd` | Состояние/команда правого Dex1 |
| `rt/inspire/cmd` / `state` | Команды/состояния Inspire DFX |
| `rt/inspire_hand/ctrl/l` / `r` | Команды Inspire FTP |
| `rt/inspire_hand/state/l` / `r` | Состояния Inspire FTP |
| `rt/brainco/left/cmd` / `state` | Левая BrainCo |
| `rt/brainco/right/cmd` / `state` | Правая BrainCo |
| `rt/reset_pose/cmd` | Сброс сцены симулятора |

Если `G1_29_ArmController` не получает `rt/lowstate` за 5 секунд, приложение завершает запуск. Обычно это означает неверный `--network-interface`, неправильный DDS-домен или отсутствие источника состояния робота/симулятора.

## 23. Конфигурация клиента камер `cam_config_client.yaml`

### Глобальный раздел `webrtc`

| Поле | Текущее значение | Назначение |
| --- | ---: | --- |
| `bitrate.min` | `2000000` бит/с | Нижняя граница битрейта при перегрузке сети |
| `bitrate.default` | `5000000` бит/с | Начальный битрейт |
| `bitrate.max` | `12000000` бит/с | Максимальный битрейт |
| `gop_length` | `60` кадров | Интервал между ключевыми кадрами |

### Общие поля каждой камеры

| Поле | Назначение |
| --- | --- |
| `enable_zmq` | Включить поток кадров ZMQ |
| `zmq_port` | TCP-порт ZMQ |
| `enable_webrtc` | Включить WebRTC-поток |
| `webrtc_port` | Порт signaling-сервера WebRTC |
| `webrtc_codec` | Кодек `h264` или `vp8` |
| `type` | Драйвер: `opencv`, `uvc` или `realsense` |
| `image_shape` | Размер `[высота, ширина]` |
| `binocular` | Содержит ли кадр левое и правое изображения |
| `fps` | Частота камеры |
| `video_id` | Номер `/dev/videoX` |
| `serial_number` | Серийный номер камеры |
| `physical_path` | Физический USB-путь; имеет высший приоритет идентификации |

Текущие клиентские камеры:

| Камера | ZMQ | WebRTC | Порты | Размер/FPS |
| --- | --- | --- | --- | --- |
| `head_camera` | Да | Да | `55555`, `60001` | `480×640`, 60 FPS, binocular |
| `left_wrist_camera` | Нет | Нет | `55556`, `60002` | `480×640`, 30 FPS |
| `right_wrist_camera` | Нет | Нет | `55557`, `60003` | `480×640`, 30 FPS |

`cam_config_client.yaml` может быть получен от сервера. При тайм-ауте `ImageClient` использует локальную копию.

## 24. Конфигурация сервера камер `cam_config_server.yaml`

Текущие серверные значения:

| Камера | Драйвер | ZMQ/WebRTC | Идентификатор | Размер/FPS |
| --- | --- | --- | --- | --- |
| `head_camera` | `uvc` | Оба включены | `video_id: 0` | `480×1280`, 30 FPS, binocular |
| `left_wrist_camera` | `uvc` | Оба включены | `video_id: 2` | `480×640`, 30 FPS |
| `right_wrist_camera` | `uvc` | Оба включены | `video_id: 4` | `480×640`, 30 FPS |

Приоритет выбора камеры:

```text
physical_path > serial_number > video_id
```

Если камера отсутствует, не рекомендуется оставлять её включённой одновременно в `enable_zmq` и `enable_webrtc`.

## 25. Внутренние пути TeleImager

| Переменная | Назначение |
| --- | --- |
| `CURRENT_DIR` | Каталог Python-модуля `image_client.py` |
| `PACKAGE_DIR` | Корень пакета `teleimager` |
| `CONFIG_CLIENT_PATH` | Путь к `cam_config_client.yaml` |
| `CONFIG_SERVER_PATH` | Путь к `cam_config_server.yaml` |
| `CONFIG_PATH` | Активный путь конфигурации image server |
| `module_dir` | Корень пакета для поиска сертификатов |
| `default_cert` / `default_key` | Сертификаты внутри пакета |
| `env_cert` / `env_key` | Значения `XR_TELEOP_CERT` и `XR_TELEOP_KEY` |
| `user_config_dir` | `~/.config/xr_teleoperate` |
| `user_cert` / `user_key` | Пользовательские сертификаты |
| `CERT_PEM_PATH` / `KEY_PEM_PATH` | Окончательно выбранные абсолютные пути |
| `LOGO_SVG_PATH` | Путь к логотипу веб-сервера |
| `_GOP_LENGTH` | Активный интервал ключевых кадров WebRTC |

## 26. Переменные TeleVuer

### Настройки конструктора

| Переменная | Назначение |
| --- | --- |
| `use_hand_tracking` | `True`: tracking рук; `False`: Touch-контроллеры |
| `binocular` | Делить ли изображение на левый и правый глаз |
| `img_shape` | Входной размер изображения |
| `display_fps` | Частота обновления XR-изображения |
| `display_mode` | `immersive`, `ego` или `pass-through` |
| `zmq` | Изображение поступает через локальный ZMQ |
| `webrtc` | Изображение поступает непосредственно через WebRTC |
| `webrtc_url` | URL `/offer` сервера TeleImager |
| `cert_file` / `key_file` | Явные пути сертификата и ключа |
| `return_hand_rot_data` | Возвращать ли вращения всех суставов tracking-рук |
| `arm_reference_mode` | Система отсчёта рук: `head_position` или `head_yaw` |

### Вычисляемые параметры изображения

| Переменная | Назначение |
| --- | --- |
| `self.img_shape` | Полная форма `(height, width, 3)` |
| `self.img_height` | Высота изображения |
| `self.img_width` | Ширина одного глаза или всего монокулярного кадра |
| `self.aspect_ratio` | Отношение ширины к высоте |
| `self.latest_frame` | Последний BGR-кадр для XR |
| `self.new_frame_event` | Сигнал появления нового кадра |
| `self.stop_writer_event` | Запрос остановки writer-потока |

### Разделяемые XR-данные

| Переменная | Размер/тип | Назначение |
| --- | --- | --- |
| `head_pose_shared` | 16 `double` | Матрица позы головы 4×4 |
| `left_arm_pose_shared` | 16 `double` | Матрица левого контроллера/запястья |
| `right_arm_pose_shared` | 16 `double` | Матрица правого контроллера/запястья |
| `motion_data_ready_shared` | `bool` | Было получено XR-событие |
| `left_hand_position_shared` | 75 `double` | 25 позиций суставов левой tracking-руки |
| `right_hand_position_shared` | 75 `double` | 25 позиций правой tracking-руки |
| `left_hand_orientation_shared` | 225 `double` | 25 матриц вращения 3×3 слева |
| `right_hand_orientation_shared` | 225 `double` | 25 матриц вращения 3×3 справа |
| `left_ctrl_trigger_shared` / `right_ctrl_trigger_shared` | `bool` | Цифровой статус курка |
| `left_ctrl_triggerValue_shared` / `right_ctrl_triggerValue_shared` | `double` | Аналоговый курок |
| `left_ctrl_squeeze_shared` / `right_ctrl_squeeze_shared` | `bool` | Цифровой статус grip |
| `left_ctrl_squeezeValue_shared` / `right_ctrl_squeezeValue_shared` | `double` | Аналоговый grip |
| `left_ctrl_thumbstickValue_shared` / `right_ctrl_thumbstickValue_shared` | 2 `double` | Оси стика |
| `left_ctrl_aButton_shared` / `right_ctrl_aButton_shared` | `bool` | Кнопки X/A |
| `left_ctrl_bButton_shared` / `right_ctrl_bButton_shared` | `bool` | Кнопки Y/B |

## 27. Матрицы систем координат TeleVuer

| Переменная | Размер | Назначение |
| --- | --- | --- |
| `T_TO_UNITREE_HUMANOID_LEFT_ARM` | 4×4 | Начальное преобразование левой руки к системе Unitree |
| `T_TO_UNITREE_HUMANOID_RIGHT_ARM` | 4×4 | Начальное преобразование правой руки |
| `T_TO_UNITREE_HAND` | 4×4 | Преобразование системы координат кисти |
| `T_ROBOT_OPENXR` | 4×4 | Переход от OpenXR basis к robot basis |
| `T_OPENXR_ROBOT` | 4×4 | Обратное преобразование |
| `R_ROBOT_OPENXR` | 3×3 | Вращательная часть перехода OpenXR → robot |
| `R_OPENXR_ROBOT` | 3×3 | Вращательная часть robot → OpenXR |
| `CONST_HEAD_POSE` | 4×4 | Резервная начальная поза головы |
| `CONST_RIGHT_ARM_POSE` | 4×4 | Резервная начальная поза правой руки |
| `CONST_LEFT_ARM_POSE` | 4×4 | Резервная начальная поза левой руки |
| `CONST_HAND_ROT` | 25×3×3 | Единичные вращения суставов кисти по умолчанию |

## 28. Конфигурации ретаргетинга рук

Файлы `assets/unitree_hand/unitree_dex3.yml`, `assets/brainco_hand/brainco.yml` и `assets/inspire_hand/inspire_hand.yml` имеют одинаковую структуру.

| Поле | Назначение |
| --- | --- |
| `left` / `right` | Независимые настройки левой и правой кисти |
| `type` | Алгоритм `DexPilot` или `vector` |
| `urdf_path` | URDF выбранной кисти |
| `target_joint_names` | Суставы, которыми управляет оптимизатор |
| `wrist_link_name` | Базовое звено кисти |
| `finger_tip_link_names` | Концевые звенья пальцев |
| `target_link_human_indices_dexpilot` | Пары индексов человеческой руки для DexPilot |
| `target_origin_link_names` | Начальные звенья векторных задач |
| `target_task_link_names` | Конечные звенья векторных задач |
| `target_link_human_indices_vector` | Индексы XR-суставов для vector-retargeting |
| `scaling_factor` | Масштаб между человеческой и роботизированной кистью |
| `low_pass_alpha` | Коэффициент НЧ-фильтра; меньше — плавнее, но больше задержка |

Текущие масштабы:

| Кисть | `scaling_factor` | `low_pass_alpha` |
| --- | ---: | ---: |
| Dex3 | `1.0` | `0.2` |
| BrainCo | `1.0` | `0.2` |
| Inspire | `1.2` | `0.2` |

Новый controller-режим Dex3 не использует оптимизатор ретаргетинга: он напрямую преобразует курок и grip в семь углов. YAML Dex3 продолжает использоваться в режиме `--input-mode=hand`.

## 29. Переменные записи эпизодов

| Переменная/поле | Назначение |
| --- | --- |
| `task_dir` | Корневой каталог данных |
| `task_name` | Имя задачи и подкаталога |
| `task_goal` | Цель эпизода |
| `task_desc` | Описание эпизода |
| `task_steps` | План действий |
| `frequency` | Частота записи |
| `rerun_log` | Включать интерактивную визуализацию Rerun |
| `left_ee_state` / `right_ee_state` | Измерения конечных эффекторов |
| `left_hand_action` / `right_hand_action` | Команды конечных эффекторов |
| `left_arm_state` / `right_arm_state` | Измеренные суставы манипуляторов |
| `left_arm_action` / `right_arm_action` | IK-команды манипуляторов |
| `current_body_state` | Состояние корпуса при `--motion` |
| `current_body_action` | Реально применённая команда `[vx, vy, vyaw]` |
| `colors` | Словарь цветных кадров |
| `depths` | Словарь глубины |
| `states` | Иерархия сохранённых состояний |
| `actions` | Иерархия сохранённых команд |

## 30. Переменные IPC и клавиатуры

| Переменная/команда | Назначение |
| --- | --- |
| `key` | Символ, полученный обработчиком клавиатуры |
| `r` | Устанавливает `START=True` |
| `s` | Устанавливает `RECORD_TOGGLE=True`, когда управление уже начато |
| `q` | Устанавливает `STOP=True` |
| `on_press` | Callback клавиатуры или IPC |
| `get_state` | Heartbeat-состояние IPC |
| `until` | Условие завершения `sshkeyboard`; используется `None` |
| `sequential` | Обрабатывать ли клавиши последовательно; используется `False` |

## 31. Сетевые адреса и порты

| Адрес/порт | Назначение |
| --- | --- |
| `<host-ip>:8012` | HTTPS и WSS сервера TeleVuer |
| `192.168.123.164:60000` | Получение конфигурации TeleImager |
| `192.168.123.164:60001` | WebRTC head camera и `/offer` |
| `55555` | ZMQ head camera |
| `55556` | ZMQ левой wrist camera |
| `55557` | ZMQ правой wrist camera |
| `60002` | WebRTC левой wrist camera |
| `60003` | WebRTC правой wrist camera |

URL подключения Quest:

```text
https://<IP-компьютера>:8012/?ws=wss://<IP-компьютера>:8012
```

Альтернативный клиент:

```text
https://vuer.ai?ws=wss://<IP-компьютера>:8012
```

## 32. Переменные симуляции

| Переменная/параметр | Назначение |
| --- | --- |
| `args.sim` | Переключает приложение в DDS-домен `1` |
| `simulation_mode` | Передаёт режим контроллерам робота |
| `reset_pose_publisher` | Публикует строковую категорию сброса |
| `category` | Код типа сброса сцены |
| `sim_state_subscriber` | Читает полное состояние Isaac Lab |
| `sim_state` | Снимок состояния симуляции для записи |
| `--enable_cameras` | Включает камеры Isaac Sim |
| `--enable_dex3_dds` | Включает DDS кистей Dex3 |
| `--robot_type g129` | Выбирает модель G1 29 DoF |
| `--device cpu` | Запускает вычисление физики на CPU |

## 33. Быстрая проверка окружения

```bash
# Активное Python-окружение
conda activate tv
python --version

# Сертификаты
echo "$XR_TELEOP_CERT"
echo "$XR_TELEOP_KEY"
openssl x509 -in "$XR_TELEOP_CERT" -noout -subject -ext subjectAltName

# Сетевые интерфейсы
ip -brief address

# Открытые серверные порты
ss -lntp | grep -E '8012|60000|60001'

# Тесты проекта
MPLCONFIGDIR=/tmp/xr_teleoperate_mpl python -m unittest discover -v -s tests
```

## 34. Что не является переменной окружения

- `server_ext.cnf`, YAML и TOML — конфигурационные файлы, а не переменные shell;
- `--network-interface`, `--sim`, `--motion` — аргументы командной строки;
- `START`, `STOP`, `READY` — переменные состояния Python-процесса;
- `XR_TELEOP_CERT`, `XR_TELEOP_KEY` и `HOME` — настоящие переменные окружения ОС;
- DDS-топики — имена каналов обмена сообщениями;
- `q`, `dq`, `tau`, `kp`, `kd` — поля моторной команды.

Такое разделение важно: изменение shell-переменной выполняется через `export`, аргумента — в команде запуска, YAML-параметра — в конфигурационном файле, а Python-константы — в исходном коде.

## 35. Переменные записи эпизодов `EpisodeWriter`

Файл: `teleop/utils/episode_writer.py`.

| Переменная | Назначение |
| --- | --- |
| `task_dir` / `self.task_dir` | Корневой каталог датасета, в котором создаются `episode_XXXX` |
| `task_goal` | Текстовая формулировка цели задания |
| `task_desc` | Подробное описание задания |
| `task_steps` | Последовательность шагов задания |
| `frequency` / `self.frequency` | Частота записи кадров и телеметрии в герцах |
| `image_size` / `self.image_size` | Размер сохраняемого изображения в формате `[width, height]` |
| `rerun_log` / `self.rerun_log` | Включает онлайн-визуализацию данных через Rerun |
| `self.text` | Словарь метаданных `goal`, `desc` и `steps` |
| `self.info` | Метаданные датасета: версия, дата, автор, параметры изображения, аудио и имена суставов |
| `self.item_id` | Номер текущего элемента внутри эпизода; начинается с `-1` |
| `self.episode_id` | Номер текущего эпизода; определяется также по уже существующим каталогам |
| `self.is_available` | Разрешено ли сейчас создание нового эпизода |
| `self.item_data_queue` | Неограниченная очередь элементов, ожидающих записи на диск |
| `self.stop_worker` | Команда фоновому потоку завершить обработку очереди |
| `self.need_save` | Признак запроса на завершение и сохранение эпизода |
| `self.worker_thread` | Фоновый поток `process_queue()` |
| `self.rerun_logger` | Объект визуализации уже записываемых данных |
| `self.online_logger` | Дополнительный Rerun-логгер, создаваемый при старте эпизода |
| `self.episode_dir` | Каталог конкретного эпизода, например `episode_0001` |
| `self.color_dir` | Подкаталог цветных кадров `colors` |
| `self.depth_dir` | Подкаталог карт глубины `depths` |
| `self.audio_dir` | Подкаталог аудиоданных `audios` |
| `self.json_path` | Путь к итоговому `data.json` |
| `self.first_item` | Указывает, нужно ли ставить запятую перед следующей JSON-записью |

Один элемент `item_data` имеет следующие поля:

| Поле | Содержимое |
| --- | --- |
| `idx` | Порядковый номер элемента |
| `colors` | Словарь цветных кадров с именами камер |
| `depths` | Словарь кадров глубины |
| `states` | Фактические положения робота и захватов |
| `actions` | Отправленные целевые команды |
| `tactiles` | Тактильные данные, если они доступны |
| `audios` | Аудиоданные по микрофонам |
| `sim_state` | Полное состояние симулятора |

Локальные переменные `color_key`, `depth_key` и `mic` являются именами источников; `color_name`, `depth_name` и `audio_name` — сформированными именами файлов. `current_record_time` содержит время обработки элемента для диагностического сообщения.

## 36. Переменные IPC-сервера и IPC-клиента

Файл: `teleop/utils/ipc.py`. IPC здесь используется для внешнего запуска, остановки, переключения записи и чтения heartbeat.

### `IPC_Server`

| Переменная | Назначение |
| --- | --- |
| `cmd_map` | Преобразует `CMD_START`, `CMD_STOP`, `CMD_RECORD_TOGGLE` в клавиши `r`, `q`, `s` |
| `on_press` / `self.on_press` | Функция, которая обрабатывает полученную команду как нажатие клавиши |
| `get_state` | Функция получения текущего состояния приложения для heartbeat |
| `hb_fps` | Частота публикации heartbeat |
| `self._hb_interval` | Период heartbeat, вычисленный как `1 / hb_fps` |
| `self._running` | Флаг работы циклов IPC-сервера |
| `self.rep_socket` | ZMQ REP-сокет команд `ipc://@xr_teleoperate_data.ipc` |
| `self.pub_socket` | ZMQ PUB-сокет heartbeat `ipc://@xr_teleoperate_hb.ipc` |
| `self._data_loop_thread` | Поток приёма команд |
| `self._hb_loop_thread` | Поток публикации heartbeat |
| `reqid` | Уникальный идентификатор запроса клиента |
| `repid` | Идентификатор запроса, возвращённый в ответе |
| `cmd` | Строковая команда клиента |
| `status` | Результат обработки: обычно `ok` или `error` |
| `state` | Словарь текущего состояния, отправляемый подписчикам |

### `IPC_Client`

| Переменная | Назначение |
| --- | --- |
| `self.ctx` | Контекст ZeroMQ |
| `self._hb_running` | Флаг работы потока heartbeat |
| `self._hb_last_time` | Монотонное время последнего heartbeat |
| `self._hb_latest_state` | Последнее состояние, полученное от сервера |
| `self._hb_online` | Считает ли клиент сервер доступным |
| `self._hb_interval` | Ожидаемый интервал между heartbeat |
| `self._hb_timeout` | Тайм-аут офлайн-состояния, равный пяти интервалам |
| `self._hb_lock` | Блокировка данных heartbeat между потоками |
| `self.sub_socket` | ZMQ SUB-сокет для heartbeat |
| `self.req_socket` | ZMQ REQ-сокет для команд |
| `self._hb_thread` | Поток чтения heartbeat |
| `consecutive` | Количество последовательных heartbeat; онлайн устанавливается после трёх |
| `reply` | JSON-ответ IPC-сервера |

## 37. Переменные состояния симулятора в shared memory

Файл: `teleop/utils/sim_state_topic.py`.

### `SharedMemoryManager`

| Переменная | Назначение |
| --- | --- |
| `name` | Имя существующего блока shared memory; `None` создаёт новый |
| `size` / `self.size` | Размер блока памяти в байтах |
| `self.lock` | Реентерабельная блокировка операций чтения и записи |
| `self.shm` | Объект `multiprocessing.shared_memory.SharedMemory` |
| `self.shm_name` | Фактическое имя блока памяти |
| `self.created` | Создан ли блок этим объектом; определяет, нужно ли выполнять `unlink()` |
| `json_str` | Состояние симулятора после сериализации в JSON |
| `json_bytes` | UTF-8 представление JSON для записи в память |
| `timestamp` | 32-битная Unix-метка времени в первых четырёх байтах блока |
| `data_len` | Длина JSON в следующих четырёх байтах |
| `data` | Десериализованный словарь; при чтении получает поле `_timestamp` |

Первые 8 байт shared memory заняты меткой времени и длиной. Полезная нагрузка начинается с байта 8.

### `SimStateSubscriber`

| Переменная | Назначение |
| --- | --- |
| `shm_name` / `self.shm_name` | Имя памяти, по умолчанию `sim_state_cmd_data` |
| `shm_size` / `self.shm_size` | Размер памяти, по умолчанию `4096` байт |
| `self.running` | Флаг работы подписчика |
| `self.subscriber` | DDS-подписчик строки из `rt/sim_state` |
| `self.subscribe_thread` | Поток чтения DDS |
| `self.shared_memory` | Экземпляр `SharedMemoryManager` |
| `msg` | Полученное DDS-сообщение `String_` |

## 38. Переменные сглаживающего фильтра

Файл: `teleop/utils/weighted_moving_filter.py`.

| Переменная | Назначение |
| --- | --- |
| `weights` | Вес каждого отсчёта окна; сумма должна быть равна `1.0` |
| `data_size` | Число значений в одном входном векторе |
| `self._window_size` | Размер окна, равный длине `weights` |
| `self._weights` | Веса в виде массива NumPy |
| `self._data_size` | Проверяемая длина входного вектора |
| `self._filtered_data` | Последний результат фильтрации |
| `self._data_queue` | История уникальных входных векторов |
| `new_data` | Новый вектор, передаваемый в `add_data()` |
| `data_array` | История, временно преобразованная в NumPy-массив |

Новые веса применяются в обратном порядке: последний отсчёт получает первый вес из списка. Повторяющийся без изменений вектор в очередь не добавляется.

## 39. Переменные переназначения движений кистей

Файл: `teleop/robot_control/hand_retargeting.py`.

| Переменная | Назначение |
| --- | --- |
| `hand_type` | Выбирает модель `INSPIRE_HAND`, `UNITREE_DEX3` или `BRAINCO_HAND` |
| `config_file_path` | Путь к YAML выбранной модели кисти |
| `self.cfg` | Загруженная конфигурация секций `left` и `right` |
| `left_retargeting_config` | Конфигурация алгоритма для левой кисти |
| `right_retargeting_config` | Конфигурация алгоритма для правой кисти |
| `self.left_retargeting` | Построенный retargeting-объект левой кисти |
| `self.right_retargeting` | Построенный retargeting-объект правой кисти |
| `self.left_retargeting_joint_names` | Порядок суставов в результате левого retargeting |
| `self.right_retargeting_joint_names` | Порядок суставов в результате правого retargeting |
| `self.left_indices` | Пары ключевых точек человеческой левой кисти для оптимизатора |
| `self.right_indices` | Пары ключевых точек человеческой правой кисти |
| `self.left_dex3_api_joint_names` | Канонический DDS-порядок 7 суставов левой Dex3 |
| `self.right_dex3_api_joint_names` | Канонический DDS-порядок 7 суставов правой Dex3 |
| `self.left_inspire_api_joint_names` | Аппаратный порядок 6 приводов левой Inspire |
| `self.right_inspire_api_joint_names` | Аппаратный порядок 6 приводов правой Inspire |
| `self.left_brainco_api_joint_names` | Аппаратный порядок 6 приводов левой BrainCo |
| `self.right_brainco_api_joint_names` | Аппаратный порядок 6 приводов правой BrainCo |
| `self.left_dex_retargeting_to_hardware` | Индексы перестановки результата в аппаратный порядок слева |
| `self.right_dex_retargeting_to_hardware` | Индексы перестановки результата в аппаратный порядок справа |

Варианты перечисления с окончанием `_Unit_Test` используют пути, рассчитанные на запуск теста из другого рабочего каталога.

## 40. Общие переменные контроллеров рук BrainCo и Inspire

Файлы: `teleop/robot_control/robot_hand_brainco.py` и `teleop/robot_control/robot_hand_inspire.py`.

| Переменная | Назначение |
| --- | --- |
| `brainco_Num_Motors` | Количество приводов одной кисти BrainCo: `6` |
| `Inspire_Num_Motors` | Количество приводов одной кисти Inspire: `6` |
| `fps` / `self.fps` | Частота управляющего цикла кисти |
| `Unit_Test` / `self.Unit_Test` | Переключает тестовые пути и заглушки |
| `simulation_mode` / `self.simulation_mode` | Выбирает симуляционные или аппаратные сообщения |
| `self.hand_retargeting` | Преобразователь 25 точек XR-кисти в моторные суставы |
| `self.hand_sub_ready` | Показывает, получено ли первое состояние кисти |
| `self.left_hand_state_array` | Массив фактических положений левой кисти |
| `self.right_hand_state_array` | Массив фактических положений правой кисти |
| `self.left_hand_msg` | Последняя команда или состояние левой кисти |
| `self.right_hand_msg` | Последняя команда или состояние правой кисти |
| `self.subscribe_state_thread` | Поток подписки на состояние приводов |
| `self.control_process` | Отдельный процесс вычисления и публикации команд |
| `self.running` | Флаг работы подписки |
| `self.inspire_hand_default` | Начальная безопасная команда Inspire FTP |
| `trigger_value` | Аналоговое значение курка Quest |
| `squeeze_value` | Аналоговое значение бокового grip Quest |
| `normalized_trigger` | Курок после преобразования диапазона `10…0` в `0…1` |

Имена `LeftHandCmb_publisher` и `RightHandCmb_publisher` в BrainCo означают DDS-публикаторы команд (в имени исходника используется `Cmb`, хотя по смыслу это `Cmd`). `LeftHandState_subscriber` и `RightHandState_subscriber` читают обратную связь.

## 41. Общие переменные контроллеров рук робота

Файл: `teleop/robot_control/robot_arm.py`.

| Переменная | Назначение |
| --- | --- |
| `motion_mode` / `self.motion_mode` | Учитывает, включено ли управление движением корпуса |
| `simulation_mode` / `self.simulation_mode` | Выбирает DDS-домен и формат работы симулятора |
| `self.control_dt` | Период управляющего цикла рук |
| `self.q_target` | Целевые углы суставов двух рук |
| `self.tauff_target` | Feed-forward моменты суставов |
| `self.all_motor_q` | Последний полный вектор положений моторов робота |
| `self.lowcmd_publisher` | DDS-публикатор низкоуровневой команды |
| `self.lowstate_subscriber` | DDS-подписчик низкоуровневого состояния |
| `self.lowstate_buffer` | Потокобезопасное хранение последнего LowState |
| `self.lowstate_sub_ready` | Получено ли первое корректное LowState |
| `self.subscribe_thread` | Поток чтения LowState |
| `self.publish_thread` | Поток публикации LowCmd |
| `self.running` | Флаг работы потоков контроллера |
| `self.msg` | Составляемое DDS-сообщение команды |
| `self.crc` | Вычислитель контрольной суммы LowCmd |
| `self.mode_machine` | Текущий режим низкоуровневого контроллера робота |
| `self.arm_velocity_limit` | Ограничение скорости суставов рук |
| `self.kp_high`, `self.kd_high` | PD-коэффициенты более мощных приводов |
| `self.kp_medium`, `self.kd_medium` | PD-коэффициенты приводов средней мощности |
| `self.kp_low`, `self.kd_low` | PD-коэффициенты менее мощных приводов |
| `self.kp_wrist`, `self.kd_wrist` | PD-коэффициенты запястий |
| `self.kp_head`, `self.kd_head` | PD-коэффициенты головы у моделей R1 |
| `self.gripper_kp`, `self.gripper_kd` | PD-коэффициенты встроенного захвата Dex1 |
| `self.gripper_q_target` | Целевая позиция встроенного захвата |
| `self.gripper_smooth_filter` | Сглаживание команды Dex1 |
| `self.ctrl_lock` / `self.lock` | Блокировки совместного доступа к состоянию и командам |

Классы `G1_29_ArmController`, `G1_23_ArmController`, `H1_2_ArmController`, `H1_ArmController`, `H2_ArmController`, `R1_A5_ArmController` и `R1_A7_ArmController` используют этот общий набор, но имеют разные индексы моторов и коэффициенты.

## 42. Переменные обратной кинематики рук

Файл: `teleop/robot_control/robot_arm_ik.py`.

| Переменная | Назначение |
| --- | --- |
| `Unit_Test` / `self.Unit_Test` | Переключает пути ресурсов для тестового запуска |
| `Visualization` / `self.Visualization` | Включает окно визуализации модели |
| `model_dir` / `self.model_dir` | Каталог модели робота |
| `urdf_path` / `self.urdf_path` | Путь к URDF |
| `cache_path` / `self.cache_path` | Путь к кэшу подготовленной модели |
| `self.robot` | Полная модель робота Pinocchio |
| `self.reduced_robot` | Модель после блокировки неуправляемых суставов |
| `self.mixed_jointsToLockIDs` | ID суставов, исключённых из задачи IK |
| `self.model`, `self.data` | Кинематическая модель Pinocchio и её рабочие данные |
| `self.cmodel`, `self.cdata` | CasADi-представление модели и данных |
| `self.cq` | Символьный вектор конфигурации суставов |
| `self.L_hand_id`, `self.R_hand_id` | ID рамок левой и правой кистей |
| `self.cTf_l`, `self.cTf_r` | Вычисленные преобразования кистей относительно корпуса |
| `self.opti` | Задача нелинейной оптимизации CasADi |
| `self.var_q` | Оптимизируемый вектор углов рук |
| `self.var_q_last` | Предыдущий вектор углов для сглаживания |
| `self.param_tf_l`, `self.param_tf_r` | Целевые матрицы поз левой и правой кистей |
| `self.translational_error` | Ошибка положения кистей |
| `self.rotational_error` | Ошибка ориентации кистей |
| `self.translational_cost` | Вес или выражение стоимости ошибки положения |
| `self.rotation_cost` | Стоимость ошибки ориентации |
| `self.regularization_cost` | Штраф за нежелательную конфигурацию суставов |
| `self.smooth_cost` | Штраф за резкое отличие от предыдущего решения |
| `self.smooth_filter` | Постфильтр рассчитанных углов |
| `self.scale_arms` | Масштабирование целевой длины/положения рук |
| `self.vis` | Объект визуализатора, если `Visualization=True` |

## 43. Переменные получения изображений

Файл: `teleop/teleimager/src/teleimager/image_client.py`.

| Переменная | Назначение |
| --- | --- |
| `CURRENT_DIR` | Каталог файла `image_client.py` |
| `PACKAGE_DIR` | Корень пакета `teleimager` |
| `CONFIG_CLIENT_PATH` | Путь к локальному `cam_config_client.yaml` |
| `CONFIG_SERVER_PATH` | Резервный путь к `cam_config_server.yaml` |
| `self.buffer` | Три ячейки кольцевого буфера последнего кадра |
| `self.write_index` | Индекс следующей записи в кольцевой буфер |
| `self.latest_index` | Индекс самого нового кадра |
| `self.read_index` | Индекс кадра, который сейчас читает потребитель |
| `self.lock` | Блокировка кольцевого буфера |
| `self._times` | Окно длительностей кадров для расчёта FPS |
| `self._last_tick` | Время предыдущего принятого кадра |
| `self._fps` | Рассчитанная частота кадров |
| `host` / `self._host` | IP-адрес сервера изображений; обычно `192.168.123.164` |
| `port` / `self._port` | Порт конкретного ZMQ-потока |
| `request_port` / `self._request_port` | Порт запроса конфигурации, по умолчанию `60000` |
| `request_bgr` / `self._request_bgr` | Нужно ли дополнительно декодировать JPEG в BGR |
| `self._context` | Контекст ZeroMQ |
| `self._socket` | ZMQ-сокет издателя, подписчика или запросчика |
| `self._poller` | Объект ожидания входных ZMQ-событий |
| `self._running` | Флаг работы фонового потока |
| `self._queue` | Очередь публикации, сохраняющая только актуальное сообщение |
| `self._started` | Событие готовности сокета |
| `self._jpg_3ring_buffer` | Кольцевой буфер JPEG-байтов |
| `self._bgr_3ring_buffer` | Кольцевой буфер декодированных BGR-кадров |
| `self._bgr_decode_queue` | Очередь кадров на декодирование |
| `self._decoder_thread` | Фоновый поток JPEG → BGR |
| `self._fps_monitor` | Измеритель реальной частоты входящего потока |
| `self._subscriber_threads` | Общие подписчики, индексируемые парой `(host, port)` |
| `self._publisher_threads` | Общие издатели, индексируемые парой `(host, port)` |
| `self._ref_count` | Число клиентов общего менеджера подписчиков |
| `self._cam_config` | Полученная либо локальная конфигурация камер |
| `self._requester` | Клиент запроса конфигурации камеры |
| `self._subscriber_manager` | Менеджер ZMQ-подписок на камеры |
| `self._closed` | Защита от повторного закрытия клиента |
| `TeleImage.jpg` | Последний JPEG-кадр |
| `TeleImage._bgr` | Последний декодированный BGR-кадр |
| `TeleImage.fps` | Измеренная частота данного видеопотока |

Если запрос к `host:60000` завершается по тайм-ауту, `get_local_config()` использует локальный YAML. Именно это означает сообщение `using local config` — оно не обязательно означает ошибку всего приложения.

## 44. Переменные сервера изображений и движения корпуса

Файлы: `teleop/teleimager/src/teleimager/image_server.py` и `teleop/utils/motion_switcher.py`.

### Сервер изображений

| Переменная | Назначение |
| --- | --- |
| `CONFIG_PATH` | Путь к основной YAML-конфигурации сервера камер |
| `CERT_PEM_PATH` | Итоговый путь к TLS-сертификату |
| `KEY_PEM_PATH` | Итоговый путь к приватному TLS-ключу |
| `LOGO_SVG_PATH` | Путь к логотипу веб-страницы сервера |
| `_GOP_LENGTH` | Интервал ключевых кадров видеокодека |
| `self._cam_config` / `self.cam_config` | Загруженная конфигурация источников видео |
| `self._image_source` | Тип источника: камера робота, UVC, RealSense или Isaac Sim |
| `self._device` | Физическое устройство либо идентификатор камеры |
| `self._fps` | Требуемая частота кадров |
| `self._img_shape` | Размер выходного изображения |
| `self._enable_zmq` | Включает публикацию кадров через ZMQ |
| `self._enable_webrtc` | Включает передачу WebRTC |
| `self._zmq_port` | Порт ZMQ конкретной камеры |
| `self._webrtc_port` | HTTPS/WebRTC-порт камеры |
| `self._enable_depth` | Включает поток глубины, если камера его поддерживает |
| `self._frame_queue` | Очередь кадров для асинхронной отправки |
| `self._latest_depth` | Последняя карта глубины |
| `self._running` | Флаг работы камеры или издателя |
| `self._stop_event` | Событие завершения рабочего потока |

### Переключение режима и локомоция

| Переменная | Назначение |
| --- | --- |
| `self.msc` | `MotionSwitcherClient`, переключающий режимы `debug` и `ai` |
| `status` | Код результата операции Motion Switcher |
| `result` | Словарь текущего режима; `result['name']` содержит его имя |
| `self.client` | Низкоуровневый `LocoClient` робота G1 |
| `vx` | Продольная скорость корпуса |
| `vy` | Поперечная скорость корпуса |
| `vyaw` | Угловая скорость поворота вокруг вертикальной оси |
| `continous_move` | Режим длительной команды движения; в обёртке установлен в `False` |

`Enter_Debug_Mode()` освобождает занятый режим перед ручным управлением. `Exit_Debug_Mode()` выбирает режим `ai`, а `Enter_Damp_Mode()` переводит робота в демпфирование.

## 45. Как поддерживать этот справочник актуальным

После добавления нового параметра проверяйте четыре источника:

1. `os.getenv(...)` и `os.environ[...]` — переменные окружения ОС;
2. `parser.add_argument(...)` — параметры командной строки;
3. `self.<имя>` и глобальные константы — состояние Python-классов;
4. файлы `*.yaml`, `*.yml`, `*.toml` и `*.cnf` — параметры конфигурации.

Команда для быстрого поиска имён в исходниках:

```bash
rg 'os\.getenv|os\.environ|add_argument|self\.[A-Za-z_][A-Za-z0-9_]*' teleop
```

Этот файл описывает переменные, влияющие на конфигурацию, обмен данными и поведение основных исполняемых подсистем. Временные счётчики циклов, имена исключений и демонстрационные переменные приведены только там, где они помогают диагностировать работу программы.

# Модуль time используется для измерения длительности цикла и выдерживания заданной частоты.
import time
# argparse разбирает параметры запуска из командной строки.
import argparse
# Value и Array хранят общие данные процессов, Lock защищает их от одновременного доступа.
from multiprocessing import Value, Array, Lock
# threading запускает обработчик клавиатуры параллельно с основным циклом управления.
import threading
# logging_mp обеспечивает безопасное логирование из нескольких процессов.
import logging_mp
# Включаем информационный уровень логирования для всего приложения.
logging_mp.basicConfig(level=logging_mp.INFO)
# Создаём именованный логгер текущего модуля.
logger_mp = logging_mp.getLogger(__name__)

# os нужен для построения абсолютных путей к каталогам проекта.
import os
# sys используется для расширения пути поиска Python-модулей.
import sys
# Получаем каталог, в котором расположен этот сценарий.
current_dir = os.path.dirname(os.path.abspath(__file__))
# Получаем корневой каталог проекта на один уровень выше.
parent_dir = os.path.dirname(current_dir)
# Разрешаем импортировать пакеты проекта при прямом запуске данного файла.
sys.path.append(parent_dir)

# Инициализатор фабрики DDS-каналов связывает программу с сетью робота или симулятора.
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
# Обёртка TeleVuer получает XR-позы и отправляет изображение в гарнитуру.
from televuer import TeleVuerWrapper
# Контроллеры отправляют рассчитанные команды различным моделям рук робота.
from teleop.robot_control.robot_arm import G1_29_ArmController, G1_29_Arm_Internal_Dex1_Controller, G1_23_ArmController, H1_2_ArmController, H1_ArmController, H2_ArmController, R1_A5_ArmController, R1_A7_ArmController
# IK-классы решают обратную кинематику для выбранной модели рук.
from teleop.robot_control.robot_arm_ik import G1_29_ArmIK, G1_23_ArmIK, H1_2_ArmIK, H1_ArmIK, H2_ArmIK, R1_A5_ArmIK, R1_A7_ArmIK
# Клиент изображений получает кадры головной и запястных камер.
from teleimager.image_client import ImageClient
# EpisodeWriter сохраняет изображения, состояния и команды одного эпизода.
from teleop.utils.episode_writer import EpisodeWriter
# IPC-сервер позволяет внешнему процессу отправлять команды запуска и записи.
from teleop.utils.ipc import IPC_Server
# MotionSwitcher и LocoClientWrapper переключают режим и управляют движением корпуса.
from teleop.utils.motion_switcher import MotionSwitcher, LocoClientWrapper
# sshkeyboard обрабатывает горячие клавиши без локального графического интерфейса.
from sshkeyboard import listen_keyboard, stop_listening

# Публикация строкового DDS-сообщения используется для сброса сцены симулятора.
from unitree_sdk2py.core.channel import ChannelPublisher
from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_


# Отправляет симулятору категорию сброса сцены.
def publish_reset_category(category: int, publisher):
    # Код категории передаётся как строка в стандартном DDS-сообщении.
    msg = String_(data=str(category))
    # Публикуем сформированное сообщение в заранее созданный канал.
    publisher.Write(msg)
    # Фиксируем отправку команды сброса в журнале.
    logger_mp.info(f"published reset category: {category}")

# state transition
START          = False  # Enable to start robot following VR user motion
STOP           = False  # Enable to begin system exit procedure
READY          = False  # Ready to (1) enter START state, (2) enter RECORD_RUNNING state
RECORD_RUNNING = False  # True if [Recording]
RECORD_TOGGLE  = False  # Toggle recording state
# Максимальный возраст скопированного набора данных Touch-контроллеров.
CONTROLLER_INPUT_TIMEOUT = 0.5
#  -------        ---------                -----------                -----------            ---------
#   state          [Ready]      ==>        [Recording]     ==>         [AutoSave]     -->     [Ready]
#  -------        ---------      |         -----------      |         -----------      |     ---------
#   START           True         |manual      True          |manual      True          |        True
#   READY           True         |set         False         |set         False         |auto    True
#   RECORD_RUNNING  False        |to          True          |to          False         |        False
#                                ∨                          ∨                          ∨
#   RECORD_TOGGLE   False       True          False        True          False                  False
#  -------        ---------                -----------                 -----------            ---------
#  ==> manual: when READY is True, set RECORD_TOGGLE=True to transition.
#  --> auto  : Auto-transition after saving data.

def on_press(key):
    """Обрабатывает управляющие клавиши r, s и q."""
    # Флаги объявлены глобальными, потому что их читает основной цикл.
    global STOP, START, RECORD_TOGGLE
    # Клавиша r разрешает начать телоуправление.
    if key == 'r':
        START = True
    # Клавиша q останавливает управление и запускает завершение программы.
    elif key == 'q':
        START = False
        STOP = True
    # Клавиша s переключает запись, но только после начала управления.
    elif key == 's' and START == True:
        RECORD_TOGGLE = True
    # Для неизвестной клавиши только записываем предупреждение.
    else:
        logger_mp.warning(f"[on_press] {key} was pressed, but no action is defined for this key.")

def get_state() -> dict:
    """Возвращает текущее состояние для heartbeat-запроса IPC-клиента."""
    # Читаем общие флаги конечного автомата.
    global START, STOP, RECORD_RUNNING, READY
    # Имена полей намеренно совпадают с именами глобальных флагов.
    return {
        "START": START,
        "STOP": STOP,
        "READY": READY,
        "RECORD_RUNNING": RECORD_RUNNING,
    }

# Основная логика выполняется только при прямом запуске файла.
if __name__ == '__main__':
    # Создаём разборщик аргументов командной строки.
    parser = argparse.ArgumentParser()
    # basic control parameters
    parser.add_argument('--frequency', type = float, default = 30.0, help = 'control and record \'s frequency')
    parser.add_argument('--input-mode', type=str, choices=['hand', 'controller'], default='hand', help='Select XR device input tracking source')
    parser.add_argument('--display-mode', type=str, choices=['immersive', 'ego', 'pass-through'], default='immersive', help='Select XR device display mode')
    parser.add_argument('--arm', type=str, choices=['G1_29', 'G1_23', 'H1_2', 'H1', 'H2', 'R1_A5', 'R1_A7'], default='G1_29', help='Select arm controller')
    parser.add_argument('--ee', type=str, choices=['dex1', 'dex1_internal', 'dex3', 'inspire_ftp', 'inspire_dfx', 'brainco'], help='Select end effector controller')
    # network parameters
    parser.add_argument('--img-server-ip', type=str, default='192.168.123.164', help='IP address of image server, used by teleimager and televuer')
    parser.add_argument('--network-interface', type=str, default=None, help='Network interface for dds communication, e.g., eth0, wlan0. If None, use default interface.')
    # mode flags
    parser.add_argument('--motion', action = 'store_true', help = 'Enable motion control mode')
    parser.add_argument('--headless', action='store_true', help='Enable headless mode (no display)')
    parser.add_argument('--sim', action = 'store_true', help = 'Enable isaac simulation mode')
    parser.add_argument('--ipc', action = 'store_true', help = 'Enable IPC server to handle input; otherwise enable sshkeyboard')
    # record mode and task info
    parser.add_argument('--record', action = 'store_true', help = 'Enable data recording mode')
    parser.add_argument('--task-dir', type = str, default = './utils/data/', help = 'path to save data')
    parser.add_argument('--task-name', type = str, default = 'pick cube', help = 'task file name for recording')
    parser.add_argument('--task-goal', type = str, default = 'pick up cube.', help = 'task goal for recording at json file')
    parser.add_argument('--task-desc', type = str, default = 'task description', help = 'task description for recording at json file')
    parser.add_argument('--task-steps', type = str, default = 'step1: do this; step2: do that;', help = 'task steps for recording at json file')

    # Преобразуем параметры командной строки в объект настроек args.
    args = parser.parse_args()
    # Полный набор аргументов выводится только при включённом уровне DEBUG.
    logger_mp.debug(f"args: {args}")

    # Встроенный Dex1 пока несовместим с управлением движением корпуса.
    if args.ee == "dex1_internal" and args.motion:
        parser.error("--ee dex1_internal does not currently support --motion.")

    # Все ресурсы создаются внутри try, чтобы секция finally безопасно их освободила.
    try:
        # setup dds communication domains id
        # Симулятор работает в DDS-домене 1, физический робот — в домене 0.
        if args.sim:
            ChannelFactoryInitialize(1, networkInterface=args.network_interface)
        else:
            ChannelFactoryInitialize(0, networkInterface=args.network_interface)

        # ipc communication mode. client usage: see utils/ipc.py
        if args.ipc:
            ipc_server = IPC_Server(on_press=on_press,get_state=get_state)
            ipc_server.start()
        # sshkeyboard communication mode
        else:
            listen_keyboard_thread = threading.Thread(target=listen_keyboard, 
                                                      kwargs={"on_press": on_press, "until": None, "sequential": False,}, 
                                                      daemon=True)
            listen_keyboard_thread.start()

        # image client
        # Подключаемся к серверу камер и запрашиваем кадры в формате BGR для OpenCV.
        img_client = ImageClient(host=args.img_server_ip, request_bgr=True)
        # Конфигурация сообщает доступность, разрешение и транспорт каждой камеры.
        camera_config = img_client.get_cam_config()
        logger_mp.debug(f"Camera config: {camera_config}")
        # Локальный кадр нужен, если passthrough/WebRTC не показывают видео самостоятельно.
        xr_need_local_img = not (args.display_mode == 'pass-through' or camera_config['head_camera']['enable_webrtc'])

        # televuer_wrapper: obtain hand pose data from the XR device and transmit the robot's head camera image to the XR device.
        # Для Dex3 дополнительная обёртка отмечает время реального WebXR-события.
        if args.ee == "dex3" and args.input_mode == "controller":
            from teleop.utils.controller_televuer import ControllerFreshnessTeleVuerWrapper
            tv_wrapper_class = ControllerFreshnessTeleVuerWrapper
        else:
            tv_wrapper_class = TeleVuerWrapper
        tv_wrapper = tv_wrapper_class(use_hand_tracking=args.input_mode == "hand",
                                      binocular=camera_config['head_camera']['binocular'],
                                      img_shape=camera_config['head_camera']['image_shape'],
                                      # maybe should decrease fps for better performance?
                                      # https://github.com/unitreerobotics/xr_teleoperate/issues/172
                                      # display_fps=camera_config['head_camera']['fps'] ? args.frequency? 30.0?
                                      display_mode=args.display_mode,
                                      zmq=camera_config['head_camera']['enable_zmq'],
                                      webrtc=camera_config['head_camera']['enable_webrtc'],
                                      webrtc_url=f"https://{args.img_server_ip}:{camera_config['head_camera']['webrtc_port']}/offer",
                                      arm_reference_mode="head_yaw"
                                      )
        
        # motion mode (G1: Regular mode R1+X, not Running mode R2+A)
        if args.motion:
            if args.input_mode == "controller":
                loco_wrapper = LocoClientWrapper()
        else:
            motion_switcher = MotionSwitcher()
            status, result = motion_switcher.Enter_Debug_Mode()
            logger_mp.info(f"Enter debug mode: {'Success' if status == 0 else 'Failed'}")

        # Общий булев флаг сообщает дочерним контроллерам о готовности XR-данных.
        xr_motion_data_ready = Value('b', False, lock=True)

        if args.ee == "dex1_internal":
            if args.arm != "G1_29":
                raise ValueError("dex1_internal is only supported with --arm G1_29.")
            left_gripper_value = Value('d', 0.0, lock=True)        # [input]
            right_gripper_value = Value('d', 0.0, lock=True)       # [input]
            dual_gripper_data_lock = Lock()
            dual_gripper_state_array = Array('d', 2, lock=False)   # current left, right gripper state(2) data.
            dual_gripper_action_array = Array('d', 2, lock=False)  # current left, right gripper action(2) data.

        # Создаём согласованную пару решателя IK и контроллера выбранной модели рук.
        if args.arm == "G1_29":
            arm_ik = G1_29_ArmIK()
            if args.ee == "dex1_internal":
                arm_ctrl = G1_29_Arm_Internal_Dex1_Controller(left_gripper_value, right_gripper_value, dual_gripper_data_lock, dual_gripper_state_array,
                                                              dual_gripper_action_array, motion_mode=args.motion, simulation_mode=args.sim, xr_motion_data_ready_in=xr_motion_data_ready)
            else:
                arm_ctrl = G1_29_ArmController(motion_mode=args.motion, simulation_mode=args.sim)
        elif args.arm == "G1_23":
            arm_ik = G1_23_ArmIK()
            arm_ctrl = G1_23_ArmController(motion_mode=args.motion, simulation_mode=args.sim)
        elif args.arm == "H1_2":
            arm_ik = H1_2_ArmIK()
            arm_ctrl = H1_2_ArmController(motion_mode=args.motion, simulation_mode=args.sim)
        elif args.arm == "H1":
            arm_ik = H1_ArmIK()
            arm_ctrl = H1_ArmController(simulation_mode=args.sim)
        elif args.arm == "H2":
            arm_ik = H2_ArmIK()
            arm_ctrl = H2_ArmController(motion_mode=args.motion, simulation_mode=args.sim)
        elif args.arm == "R1_A5":
            arm_ik = R1_A5_ArmIK()
            arm_ctrl = R1_A5_ArmController(motion_mode=args.motion, simulation_mode=args.sim)
        elif args.arm == "R1_A7":
            arm_ik = R1_A7_ArmIK()
            arm_ctrl = R1_A7_ArmController(motion_mode=args.motion, simulation_mode=args.sim)

        # Создаём контроллер конечного эффектора и разделяемые буферы его данных.
        if args.ee in ("inspire_ftp", "inspire_dfx") and args.input_mode == "controller":
            raise ValueError(f"{args.ee} does not support controller input mode.")
        elif args.ee == "dex3" and args.input_mode == "hand":
            from teleop.robot_control.robot_hand_unitree import Dex3_1_Controller
            left_hand_pos_array = Array('d', 75, lock = True)      # [input]
            right_hand_pos_array = Array('d', 75, lock = True)     # [input]
            dual_hand_data_lock = Lock()
            dual_hand_state_array = Array('d', 14, lock = False)   # [output] current left, right hand state(14) data.
            dual_hand_action_array = Array('d', 14, lock = False)  # [output] current left, right hand action(14) data.
            hand_ctrl = Dex3_1_Controller(left_hand_pos_array, right_hand_pos_array, dual_hand_data_lock, 
                                          dual_hand_state_array, dual_hand_action_array, simulation_mode=args.sim, xr_motion_data_ready_in=xr_motion_data_ready)
        # Контроллеры Meta Quest 3 управляют указательным, средним и большим пальцами Dex3.
        elif args.ee == "dex3" and args.input_mode == "controller":
            from teleop.robot_control.robot_hand_unitree import Dex3_1_Controller_MetaQuest3
            # Курок управляет указательным пальцем, а боковой grip — средним.
            left_gripper_trigger_in = Value('d', 10.0, lock=True)
            left_gripper_squeeze_in = Value('d', 0.0, lock=True)
            right_gripper_trigger_in = Value('d', 10.0, lock=True)
            right_gripper_squeeze_in = Value('d', 0.0, lock=True)
            # Один внешний lock связывает четыре значения и метку времени в единый снимок.
            controller_input_data_lock = Lock()
            controller_input_timestamp = Value('d', 0.0, lock=True)
            # Контроллер возвращает по семь состояний и команд для каждой кисти.
            dual_hand_data_lock = Lock()
            dual_hand_state_array = Array('d', 14, lock=False)
            dual_hand_action_array = Array('d', 14, lock=False)
            hand_ctrl = Dex3_1_Controller_MetaQuest3(
                left_gripper_trigger_in,
                left_gripper_squeeze_in,
                right_gripper_trigger_in,
                right_gripper_squeeze_in,
                dual_hand_data_lock,
                dual_hand_state_array,
                dual_hand_action_array,
                simulation_mode=args.sim,
                xr_motion_data_ready_in=xr_motion_data_ready,
                controller_input_data_lock=controller_input_data_lock,
                controller_input_timestamp_in=controller_input_timestamp,
                input_timeout=CONTROLLER_INPUT_TIMEOUT,
            )
        elif args.ee == "dex1":
            from teleop.robot_control.robot_hand_unitree import Dex1_1_Gripper_Controller
            left_gripper_value = Value('d', 0.0, lock=True)        # [input]
            right_gripper_value = Value('d', 0.0, lock=True)       # [input]
            dual_gripper_data_lock = Lock()
            dual_gripper_state_array = Array('d', 2, lock=False)   # current left, right gripper state(2) data.
            dual_gripper_action_array = Array('d', 2, lock=False)  # current left, right gripper action(2) data.
            gripper_ctrl = Dex1_1_Gripper_Controller(left_gripper_value, right_gripper_value, dual_gripper_data_lock, 
                                                     dual_gripper_state_array, dual_gripper_action_array, simulation_mode=args.sim, xr_motion_data_ready_in=xr_motion_data_ready)
        elif args.ee == "inspire_dfx":
            from teleop.robot_control.robot_hand_inspire import Inspire_Controller_DFX
            left_hand_pos_array = Array('d', 75, lock = True)      # [input]
            right_hand_pos_array = Array('d', 75, lock = True)     # [input]
            dual_hand_data_lock = Lock()
            dual_hand_state_array = Array('d', 12, lock = False)   # [output] current left, right hand state(12) data.
            dual_hand_action_array = Array('d', 12, lock = False)  # [output] current left, right hand action(12) data.
            hand_ctrl = Inspire_Controller_DFX(left_hand_pos_array, right_hand_pos_array, dual_hand_data_lock, dual_hand_state_array, dual_hand_action_array, simulation_mode=args.sim, xr_motion_data_ready_in=xr_motion_data_ready)
        elif args.ee == "inspire_ftp":
            from teleop.robot_control.robot_hand_inspire import Inspire_Controller_FTP
            left_hand_pos_array = Array('d', 75, lock = True)      # [input]
            right_hand_pos_array = Array('d', 75, lock = True)     # [input]
            dual_hand_data_lock = Lock()
            dual_hand_state_array = Array('d', 12, lock = False)   # [output] current left, right hand state(12) data.
            dual_hand_action_array = Array('d', 12, lock = False)  # [output] current left, right hand action(12) data.
            hand_ctrl = Inspire_Controller_FTP(left_hand_pos_array, right_hand_pos_array, dual_hand_data_lock, dual_hand_state_array, dual_hand_action_array, simulation_mode=args.sim, xr_motion_data_ready_in=xr_motion_data_ready)
        elif args.ee == "brainco" and args.input_mode == "hand":
            from teleop.robot_control.robot_hand_brainco import Brainco_Controller_hand
            left_hand_pos_array = Array('d', 75, lock = True)      # [input]
            right_hand_pos_array = Array('d', 75, lock = True)     # [input]
            dual_hand_data_lock = Lock()
            dual_hand_state_array = Array('d', 12, lock = False)   # [output] current left, right hand state(12) data.
            dual_hand_action_array = Array('d', 12, lock = False)  # [output] current left, right hand action(12) data.
            hand_ctrl = Brainco_Controller_hand(left_hand_pos_array, right_hand_pos_array, dual_hand_data_lock, 
                                                dual_hand_state_array, dual_hand_action_array, simulation_mode=args.sim, xr_motion_data_ready_in=xr_motion_data_ready)
        elif args.ee == "brainco" and args.input_mode == "controller":
            from teleop.robot_control.robot_hand_brainco import Brainco_Controller_ctrl
            left_gripper_trigger_in = Value('d', 10.0, lock=True)  # [input]
            left_gripper_squeeze_in = Value('d', 0.0, lock=True)   # [input]
            right_gripper_trigger_in = Value('d', 10.0, lock=True) # [input]
            right_gripper_squeeze_in = Value('d', 0.0, lock=True)  # [input]
            dual_hand_data_lock = Lock()
            dual_hand_state_array = Array('d', 12, lock = False)   # [output] current left, right hand state(12) data.
            dual_hand_action_array = Array('d', 12, lock = False)  # [output] current left, right hand action(12) data.
            hand_ctrl = Brainco_Controller_ctrl(left_gripper_trigger_in, left_gripper_squeeze_in, right_gripper_trigger_in, right_gripper_squeeze_in,
                                                dual_hand_data_lock, dual_hand_state_array, dual_hand_action_array, simulation_mode=args.sim, xr_motion_data_ready_in=xr_motion_data_ready)
        # Если эффектор не задан, управление кистями/захватами не создаётся.
        else:
            pass
        
        # simulation mode
        # В симуляции создаём издателя сброса позы и подписчика полного состояния сцены.
        if args.sim:
            reset_pose_publisher = ChannelPublisher("rt/reset_pose/cmd", String_)
            reset_pose_publisher.Init()
            from teleop.utils.sim_state_topic import start_sim_state_subscribe
            sim_state_subscriber = start_sim_state_subscribe()

        # record + headless / non-headless mode
        # При включённой записи готовим каталог эпизода и описание задачи.
        if args.record:
            recorder = EpisodeWriter(task_dir = os.path.join(args.task_dir, args.task_name),
                                     task_goal = args.task_goal,
                                     task_desc = args.task_desc,
                                     task_steps = args.task_steps,
                                     frequency = args.frequency, 
                                     rerun_log = not args.headless)

        logger_mp.info("----------------------------------------------------------------")
        logger_mp.info("🟢  Press [r] to start syncing the robot with your movements.")
        if args.record:
            logger_mp.info("🟡  Press [s] to START or SAVE recording (toggle cycle).")
        else:
            logger_mp.info("🔵  Recording is DISABLED (run with --record to enable).")
        logger_mp.info("🔴  Press [q] to stop and exit the program.")
        logger_mp.info("⚠️  IMPORTANT: Please keep your distance and stay safe.")
        # После полной инициализации программа готова принять команду старта.
        READY = True
        # До старта продолжаем показывать поток головной камеры в XR-гарнитуре.
        while not START and not STOP: # wait for start or stop signal.
            time.sleep(0.033)
            if args.ee == "dex3" and args.input_mode == "controller":
                hand_ctrl.raise_if_failed()
            if camera_config['head_camera']['enable_zmq'] and xr_need_local_img:
                head_img = img_client.get_head_frame()
                if head_img.bgr is not None:
                    tv_wrapper.render_to_xr(head_img.bgr)

        logger_mp.info("---------------------🚀start Tracking🚀-------------------------")

        # Последние полученные кадры хранятся между итерациями цикла.
        head_img = None
        left_wrist_img = None
        right_wrist_img = None

        # main loop. robot start to follow VR user's motion
        # Главный цикл выполняется до команды остановки с клавиатуры, IPC или контроллера.
        while not STOP:
            # Запоминаем начало итерации для последующего ограничения частоты.
            start_time = time.time()
            # get image
            if camera_config['head_camera']['enable_zmq']:
                if args.record or xr_need_local_img:
                    head_img = img_client.get_head_frame()
                if xr_need_local_img and head_img.bgr is not None:
                    tv_wrapper.render_to_xr(head_img.bgr)
            if camera_config['left_wrist_camera']['enable_zmq']:
                if args.record:
                    left_wrist_img = img_client.get_left_wrist_frame()
            if camera_config['right_wrist_camera']['enable_zmq']:
                if args.record:
                    right_wrist_img = img_client.get_right_wrist_frame()

            # record mode
            if args.record and RECORD_TOGGLE:
                RECORD_TOGGLE = False
                if not RECORD_RUNNING:
                    if recorder.create_episode():
                        RECORD_RUNNING = True
                    else:
                        logger_mp.error("Failed to create episode. Recording not started.")
                else:
                    RECORD_RUNNING = False
                    recorder.save_episode()
                    if args.sim:
                        publish_reset_category(1, reset_pose_publisher)

            # get xr's tele data
            # Получаем единый снимок поз рук, запястий, кнопок и стиков XR-устройства.
            tele_data = tv_wrapper.get_tele_data()
            controller_input_is_fresh = bool(tele_data.motion_data_ready)
            if args.ee in ("dex3", "inspire_ftp", "inspire_dfx", "brainco")  and args.input_mode == "hand":
                with left_hand_pos_array.get_lock():
                    left_hand_pos_array[:] = tele_data.left_hand_pos.flatten()
                with right_hand_pos_array.get_lock():
                    right_hand_pos_array[:] = tele_data.right_hand_pos.flatten()
            elif args.ee == "dex3" and args.input_mode == "controller":
                # Метка исходного WebXR-события копируется только вместе с теми
                # аналоговыми значениями, которые реально увидел главный цикл.
                with tv_wrapper.controller_event_timestamp_shared.get_lock():
                    raw_controller_timestamp = tv_wrapper.controller_event_timestamp_shared.value
                controller_input_is_fresh = (
                    tele_data.motion_data_ready
                    and raw_controller_timestamp > 0.0
                    and 0.0 <= time.monotonic() - raw_controller_timestamp <= CONTROLLER_INPUT_TIMEOUT
                )
                with controller_input_data_lock:
                    with left_gripper_trigger_in.get_lock():
                        left_gripper_trigger_in.value = tele_data.left_ctrl_triggerValue
                    with left_gripper_squeeze_in.get_lock():
                        left_gripper_squeeze_in.value = tele_data.left_ctrl_squeezeValue
                    with right_gripper_trigger_in.get_lock():
                        right_gripper_trigger_in.value = tele_data.right_ctrl_triggerValue
                    with right_gripper_squeeze_in.get_lock():
                        right_gripper_squeeze_in.value = tele_data.right_ctrl_squeezeValue
                    with controller_input_timestamp.get_lock():
                        controller_input_timestamp.value = raw_controller_timestamp
            elif args.ee == "brainco" and args.input_mode == "controller":
                with left_gripper_trigger_in.get_lock():
                    left_gripper_trigger_in.value = tele_data.left_ctrl_triggerValue
                with left_gripper_squeeze_in.get_lock():
                    left_gripper_squeeze_in.value = tele_data.left_ctrl_squeezeValue
                with right_gripper_trigger_in.get_lock():
                    right_gripper_trigger_in.value = tele_data.right_ctrl_triggerValue
                with right_gripper_squeeze_in.get_lock():
                    right_gripper_squeeze_in.value = tele_data.right_ctrl_squeezeValue
            elif args.ee in ("dex1", "dex1_internal") and args.input_mode == "controller":
                with left_gripper_value.get_lock():
                    left_gripper_value.value = tele_data.left_ctrl_triggerValue
                with right_gripper_value.get_lock():
                    right_gripper_value.value = tele_data.right_ctrl_triggerValue
            elif args.ee in ("dex1", "dex1_internal") and args.input_mode == "hand":
                with left_gripper_value.get_lock():
                    left_gripper_value.value = tele_data.left_hand_pinchValue
                with right_gripper_value.get_lock():
                    right_gripper_value.value = tele_data.right_hand_pinchValue
            else:
                pass
            # Атомарно передаём контроллерам признак валидности текущего XR-снимка.
            with xr_motion_data_ready.get_lock():
                xr_motion_data_ready.value = tele_data.motion_data_ready

            # Ошибка фонового контроллера Dex3 должна остановить всю сессию, а не оставить старую команду.
            if args.ee == "dex3" and args.input_mode == "controller":
                hand_ctrl.raise_if_failed()
            
            # high level control
            applied_body_action = [0.0, 0.0, 0.0]
            if args.input_mode == "controller" and args.motion:
                damping_requested = False
                if controller_input_is_fresh:
                    # quit teleoperate
                    if tele_data.right_ctrl_aButton:
                        START = False
                        STOP = True
                    else:
                        # command robot to enter damping mode. soft emergency stop function
                        if tele_data.left_ctrl_thumbstick and tele_data.right_ctrl_thumbstick:
                            loco_wrapper.Enter_Damp_Mode()
                            damping_requested = True
                        else:
                            # https://github.com/unitreerobotics/xr_teleoperate/issues/135, control, limit velocity to within 0.3
                            applied_body_action = [-tele_data.left_ctrl_thumbstickValue[1] * 0.3,
                                                   -tele_data.left_ctrl_thumbstickValue[0] * 0.3,
                                                   -tele_data.right_ctrl_thumbstickValue[0] * 0.3]
                # При устаревшем XR-снимке явно отправляется нулевая скорость.
                if not damping_requested:
                    loco_wrapper.Move(*applied_body_action)

            # После команды выхода не отправляем новые IK-команды в этой итерации.
            if STOP:
                break

            # get current robot state data.
            # Считываем положения и скорости суставов обеих рук для обратной кинематики.
            current_lr_arm_q  = arm_ctrl.get_current_dual_arm_q()
            current_lr_arm_dq = arm_ctrl.get_current_dual_arm_dq()

            # solve ik using motor data and wrist pose, then use ik results to control arms.
            # Измеряем время решения IK, чтобы диагностировать задержки управления.
            time_ik_start = time.time()
            sol_q, sol_tauff  = arm_ik.solve_ik(tele_data.left_wrist_pose, tele_data.right_wrist_pose, current_lr_arm_q, current_lr_arm_dq)
            time_ik_end = time.time()
            logger_mp.debug(f"ik:\t{round(time_ik_end - time_ik_start, 6)}")
            # Отправляем целевые углы и feed-forward моменты контроллеру рук.
            arm_ctrl.ctrl_dual_arm(sol_q, sol_tauff)

            # record data
            if args.record:
                READY = recorder.is_ready() # now ready to (2) enter RECORD_RUNNING state
                # dex hand or gripper
                if args.ee == "dex3" and args.input_mode == "hand":
                    with dual_hand_data_lock:
                        left_ee_state = dual_hand_state_array[:7]
                        right_ee_state = dual_hand_state_array[-7:]
                        left_hand_action = dual_hand_action_array[:7]
                        right_hand_action = dual_hand_action_array[-7:]
                        current_body_state = []
                        current_body_action = []
                elif args.ee == "dex3" and args.input_mode == "controller":
                    with dual_hand_data_lock:
                        left_ee_state = dual_hand_state_array[:7]
                        right_ee_state = dual_hand_state_array[-7:]
                        left_hand_action = dual_hand_action_array[:7]
                        right_hand_action = dual_hand_action_array[-7:]
                        if args.motion:
                            current_body_state = arm_ctrl.get_current_motor_q().tolist()
                            current_body_action = applied_body_action.copy()
                        else:
                            current_body_state = []
                            current_body_action = []
                elif args.ee in ("dex1", "dex1_internal") and args.input_mode == "hand":
                    with dual_gripper_data_lock:
                        left_ee_state = [dual_gripper_state_array[0]]
                        right_ee_state = [dual_gripper_state_array[1]]
                        left_hand_action = [dual_gripper_action_array[0]]
                        right_hand_action = [dual_gripper_action_array[1]]
                        current_body_state = []
                        current_body_action = []
                elif args.ee in ("dex1", "dex1_internal") and args.input_mode == "controller":
                    with dual_gripper_data_lock:
                        left_ee_state = [dual_gripper_state_array[0]]
                        right_ee_state = [dual_gripper_state_array[1]]
                        left_hand_action = [dual_gripper_action_array[0]]
                        right_hand_action = [dual_gripper_action_array[1]]
                        current_body_state = arm_ctrl.get_current_motor_q().tolist()
                        current_body_action = [-tele_data.left_ctrl_thumbstickValue[1]  * 0.3,
                                               -tele_data.left_ctrl_thumbstickValue[0]  * 0.3,
                                               -tele_data.right_ctrl_thumbstickValue[0] * 0.3]
                elif (args.ee == "inspire_dfx" or args.ee == "inspire_ftp" or args.ee == "brainco") and args.input_mode == "hand":
                    with dual_hand_data_lock:
                        left_ee_state = dual_hand_state_array[:6]
                        right_ee_state = dual_hand_state_array[-6:]
                        left_hand_action = dual_hand_action_array[:6]
                        right_hand_action = dual_hand_action_array[-6:]
                        current_body_state = []
                        current_body_action = []
                elif (args.ee == "brainco" and args.input_mode == "controller"):
                    with dual_hand_data_lock:
                        left_ee_state = dual_hand_state_array[:6]
                        right_ee_state = dual_hand_state_array[-6:]
                        left_hand_action = dual_hand_action_array[:6]
                        right_hand_action = dual_hand_action_array[-6:]
                        current_body_state = arm_ctrl.get_current_motor_q().tolist()
                        current_body_action = [-tele_data.left_ctrl_thumbstickValue[1]  * 0.3,
                                               -tele_data.left_ctrl_thumbstickValue[0]  * 0.3,
                                               -tele_data.right_ctrl_thumbstickValue[0] * 0.3]
                else:
                    left_ee_state = []
                    right_ee_state = []
                    left_hand_action = []
                    right_hand_action = []
                    current_body_state = []
                    current_body_action = []

                # arm state and action (split into left/right halves by the arm's own DOF, so it works for any variant: H1/G1_23/R1_A5 = 4/5 per arm, G1_29/R1_A7 = 7)
                # Делим объединённые векторы ровно пополам на левую и правую руки.
                half = len(current_lr_arm_q) // 2
                left_arm_state,  right_arm_state  = current_lr_arm_q[:half], current_lr_arm_q[half:]
                left_arm_action, right_arm_action = sol_q[:half], sol_q[half:]
                if RECORD_RUNNING:
                    # Словари одного временного шага собирают камеры, состояния и действия.
                    colors = {}
                    depths = {}
                    if camera_config['head_camera']['binocular']:
                        if head_img is not None:
                            colors[f"color_{0}"] = head_img.bgr[:, :camera_config['head_camera']['image_shape'][1]//2]
                            colors[f"color_{1}"] = head_img.bgr[:, camera_config['head_camera']['image_shape'][1]//2:]
                        else:
                            logger_mp.warning("Head image is None!")
                        if camera_config['left_wrist_camera']['enable_zmq']:
                            if left_wrist_img is not None:
                                colors[f"color_{2}"] = left_wrist_img.bgr
                            else:
                                logger_mp.warning("Left wrist image is None!")
                        if camera_config['right_wrist_camera']['enable_zmq']:
                            if right_wrist_img is not None:
                                colors[f"color_{3}"] = right_wrist_img.bgr
                            else:
                                logger_mp.warning("Right wrist image is None!")
                    else:
                        if head_img is not None:
                            colors[f"color_{0}"] = head_img.bgr
                        else:
                            logger_mp.warning("Head image is None!")
                        if camera_config['left_wrist_camera']['enable_zmq']:
                            if left_wrist_img is not None:
                                colors[f"color_{1}"] = left_wrist_img.bgr
                            else:
                                logger_mp.warning("Left wrist image is None!")
                        if camera_config['right_wrist_camera']['enable_zmq']:
                            if right_wrist_img is not None:
                                colors[f"color_{2}"] = right_wrist_img.bgr
                            else:
                                logger_mp.warning("Right wrist image is None!")
                    states = {
                        "left_arm": {                                                                    
                            "qpos":   left_arm_state.tolist(),    # numpy.array -> list
                            "qvel":   [],                          
                            "torque": [],                        
                        }, 
                        "right_arm": {                                                                    
                            "qpos":   right_arm_state.tolist(),       
                            "qvel":   [],                          
                            "torque": [],                         
                        },                        
                        "left_ee": {                                                                    
                            "qpos":   left_ee_state,           
                            "qvel":   [],                           
                            "torque": [],                          
                        }, 
                        "right_ee": {                                                                    
                            "qpos":   right_ee_state,       
                            "qvel":   [],                           
                            "torque": [],  
                        }, 
                        "body": {
                            "qpos": current_body_state,
                        }, 
                    }
                    actions = {
                        "left_arm": {                                   
                            "qpos":   left_arm_action.tolist(),       
                            "qvel":   [],       
                            "torque": [],      
                        }, 
                        "right_arm": {                                   
                            "qpos":   right_arm_action.tolist(),       
                            "qvel":   [],       
                            "torque": [],       
                        },                         
                        "left_ee": {                                   
                            "qpos":   left_hand_action,       
                            "qvel":   [],       
                            "torque": [],       
                        }, 
                        "right_ee": {                                   
                            "qpos":   right_hand_action,       
                            "qvel":   [],       
                            "torque": [], 
                        }, 
                        "body": {
                            "qpos": current_body_action,
                        }, 
                    }
                    if args.sim:
                        sim_state = sim_state_subscriber.read_data()            
                        recorder.add_item(colors=colors, depths=depths, states=states, actions=actions, sim_state=sim_state)
                    else:
                        recorder.add_item(colors=colors, depths=depths, states=states, actions=actions)

            # Остаток периода цикла тратим на сон, поддерживая args.frequency герц.
            current_time = time.time()
            time_elapsed = current_time - start_time
            sleep_time = max(0, (1 / args.frequency) - time_elapsed)
            time.sleep(sleep_time)
            logger_mp.debug(f"main process sleep: {sleep_time}")

    # Ctrl+C считается штатным запросом на остановку.
    except KeyboardInterrupt:
        logger_mp.info("⛔ KeyboardInterrupt, exiting program...")
    # Любую непредвиденную ошибку выводим вместе с полным стеком вызовов.
    except Exception:
        import traceback
        logger_mp.error(traceback.format_exc())
    # Независимо от причины выхода возвращаем руки домой и освобождаем все ресурсы.
    finally:
        # Перед остановкой остальных подсистем явно обнуляем скорость корпуса.
        try:
            if 'loco_wrapper' in locals():
                loco_wrapper.Move(0.0, 0.0, 0.0)
        except Exception as e:
            logger_mp.error(f"Failed to stop locomotion: {e}")

        # Контроллер Meta Quest штатно прекращает публикацию и отключает моторы Dex3.
        try:
            if 'hand_ctrl' in locals() and hasattr(hand_ctrl, "close"):
                hand_ctrl.close()
        except Exception as e:
            logger_mp.error(f"Failed to close hand controller: {e}")

        # Сначала просим руки перейти в безопасную домашнюю конфигурацию.
        try:
            arm_ctrl.ctrl_dual_arm_go_home()
        except Exception as e:
            logger_mp.error(f"Failed to ctrl_dual_arm_go_home: {e}")
        
        # Затем останавливаем выбранный источник управляющих команд.
        try:
            if args.ipc:
                ipc_server.stop()
            else:
                stop_listening()
                listen_keyboard_thread.join()
        except Exception as e:
            logger_mp.error(f"Failed to stop keyboard listener or ipc server: {e}")
        
        # Закрываем сетевое соединение с сервером изображений.
        try:
            if img_client is not None:
                img_client.close()
        except Exception as e:
            logger_mp.error(f"Failed to close image client: {e}")

        # Завершаем XR-обёртку и связанные с ней потоки/сокеты.
        try:
            tv_wrapper.close()
        except Exception as e:
            logger_mp.error(f"Failed to close televuer wrapper: {e}")

        # Здесь зарезервирован выход робота из отладочного режима.
        try:
            if not args.motion:
                pass
                # status, result = motion_switcher.Exit_Debug_Mode()
                # logger_mp.info(f"Exit debug mode: {'Success' if status == 3104 else 'Failed'}")
        except Exception as e:
            logger_mp.error(f"Failed to exit debug mode: {e}")

        # В режиме симуляции останавливаем подписку на состояние сцены.
        try:
            if args.sim:
                sim_state_subscriber.stop_subscribe()
        except Exception as e:
            logger_mp.error(f"Failed to stop sim state subscriber: {e}")
        
        # При записи принудительно закрываем writer и его фоновые ресурсы.
        try:
            if args.record:
                recorder.close()
        except Exception as e:
            logger_mp.error(f"Failed to close recorder: {e}")
        logger_mp.info("✅ Finally, exiting program.")
        exit(0)

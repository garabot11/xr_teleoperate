# for dex3-1
from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber, ChannelFactoryInitialize # dds
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import HandCmd_, HandState_                               # idl
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__HandCmd_
# for gripper
from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber, ChannelFactoryInitialize # dds
from unitree_sdk2py.idl.unitree_go.msg.dds_ import MotorCmds_, MotorStates_                           # idl
from unitree_sdk2py.idl.default import unitree_go_msg_dds__MotorCmd_

import numpy as np
from enum import IntEnum
import time
import os
import sys
import threading
from multiprocessing import Process, Array, Value, Lock

parent2_dir = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.append(parent2_dir)
from teleop.robot_control.hand_retargeting import HandRetargeting, HandType
from teleop.robot_control.dds_utils import wait_for_dds
from teleop.utils.weighted_moving_filter import WeightedMovingFilter

import logging_mp
logger_mp = logging_mp.getLogger(__name__)


Dex3_Num_Motors = 7
kTopicDex3LeftCommand = "rt/dex3/left/cmd"
kTopicDex3RightCommand = "rt/dex3/right/cmd"
kTopicDex3LeftState = "rt/dex3/left/state"
kTopicDex3RightState = "rt/dex3/right/state"

# Dex3 DDS motor order is identical for both hands:
# thumb0, thumb1, thumb2, middle0, middle1, index0, index1.
# These bounds come from assets/unitree_hand/unitree_dex3_{left,right}.urdf.
DEX3_LEFT_Q_MIN = np.array([
    -1.04719755, -0.72431163, 0.0,
    -1.57079632, -1.74532925,
    -1.57079632, -1.74532925,
])
DEX3_LEFT_Q_MAX = np.array([
    1.04719755, 0.920, 1.74532925,
    0.0, 0.0,
    0.0, 0.0,
])
DEX3_RIGHT_Q_MIN = np.array([
    -1.04719755, -0.920, -1.74532925,
    0.0, 0.0,
    0.0, 0.0,
])
DEX3_RIGHT_Q_MAX = np.array([
    1.04719755, 0.72431163, 0.0,
    1.57079632, 1.74532925,
    1.57079632, 1.74532925,
])


class Dex3_1_Controller:
    def __init__(self, left_hand_array_in, right_hand_array_in, dual_hand_data_lock = None, dual_hand_state_array_out = None,
                       dual_hand_action_array_out = None, fps = 100.0, Unit_Test = False, simulation_mode = False, xr_motion_data_ready_in = None):
        """
        [note] A *_array type parameter requires using a multiprocessing Array, because it needs to be passed to the internal child process

        left_hand_array_in: [input] Left hand skeleton data (required from XR device) to hand_ctrl.control_process

        right_hand_array_in: [input] Right hand skeleton data (required from XR device) to hand_ctrl.control_process

        dual_hand_data_lock: Data synchronization lock for dual_hand_state_array and dual_hand_action_array

        dual_hand_state_array_out: [output] Return left(7), right(7) hand motor state

        dual_hand_action_array_out: [output] Return left(7), right(7) hand motor action

        fps: Control frequency

        Unit_Test: Whether to enable unit testing

        simulation_mode: Whether to use simulation mode (default is False, which means using real robot)
        """
        logger_mp.info("Initialize Dex3_1_Controller...")

        self.fps = fps
        self.Unit_Test = Unit_Test
        self.simulation_mode = simulation_mode
        if not self.Unit_Test:
            self.hand_retargeting = HandRetargeting(HandType.UNITREE_DEX3)
        else:
            self.hand_retargeting = HandRetargeting(HandType.UNITREE_DEX3_Unit_Test)

        # initialize handcmd publisher and handstate subscriber
        self.LeftHandCmb_publisher = ChannelPublisher(kTopicDex3LeftCommand, HandCmd_)
        self.LeftHandCmb_publisher.Init()
        self.RightHandCmb_publisher = ChannelPublisher(kTopicDex3RightCommand, HandCmd_)
        self.RightHandCmb_publisher.Init()

        self.LeftHandState_subscriber = ChannelSubscriber(kTopicDex3LeftState, HandState_)
        self.LeftHandState_subscriber.Init()
        self.RightHandState_subscriber = ChannelSubscriber(kTopicDex3RightState, HandState_)
        self.RightHandState_subscriber.Init()

        # Shared Arrays for hand states
        self.left_hand_state_array  = Array('d', Dex3_Num_Motors, lock=True)  
        self.right_hand_state_array = Array('d', Dex3_Num_Motors, lock=True)

        # initialize subscribe thread
        self.subscribe_state_thread = threading.Thread(target=self._subscribe_hand_state)
        self.subscribe_state_thread.daemon = True
        self.subscribe_state_thread.start()

        while True:
            if any(self.left_hand_state_array) and any(self.right_hand_state_array):
                break
            time.sleep(0.01)
            logger_mp.warning("[Dex3_1_Controller] Waiting to subscribe dds...")
        logger_mp.info("[Dex3_1_Controller] Subscribe dds ok.")

        hand_control_process = Process(target=self.control_process, args=(left_hand_array_in, right_hand_array_in,  self.left_hand_state_array, self.right_hand_state_array,
                                                                          dual_hand_data_lock, dual_hand_state_array_out, dual_hand_action_array_out, xr_motion_data_ready_in))
        hand_control_process.daemon = True
        hand_control_process.start()

        logger_mp.info("Initialize Dex3_1_Controller OK!")

    def _subscribe_hand_state(self):
        while True:
            left_hand_msg  = self.LeftHandState_subscriber.Read()
            right_hand_msg = self.RightHandState_subscriber.Read()
            if left_hand_msg is not None and right_hand_msg is not None:
                # Update left hand state
                for idx, id in enumerate(Dex3_1_Left_JointIndex):
                    self.left_hand_state_array[idx] = left_hand_msg.motor_state[id].q
                # Update right hand state
                for idx, id in enumerate(Dex3_1_Right_JointIndex):
                    self.right_hand_state_array[idx] = right_hand_msg.motor_state[id].q
            time.sleep(0.002)
    
    class _RIS_Mode:
        def __init__(self, id=0, status=0x01, timeout=0):
            self.motor_mode = 0
            self.id = id & 0x0F  # 4 bits for id
            self.status = status & 0x07  # 3 bits for status
            self.timeout = timeout & 0x01  # 1 bit for timeout

        def _mode_to_uint8(self):
            self.motor_mode |= (self.id & 0x0F)
            self.motor_mode |= (self.status & 0x07) << 4
            self.motor_mode |= (self.timeout & 0x01) << 7
            return self.motor_mode

    def ctrl_dual_hand(self, left_q_target, right_q_target):
        """set current left, right hand motor state target q"""
        for idx, id in enumerate(Dex3_1_Left_JointIndex):
            self.left_msg.motor_cmd[id].q = left_q_target[idx]
        for idx, id in enumerate(Dex3_1_Right_JointIndex):
            self.right_msg.motor_cmd[id].q = right_q_target[idx]

        self.LeftHandCmb_publisher.Write(self.left_msg)
        self.RightHandCmb_publisher.Write(self.right_msg)
        # logger_mp.debug("hand ctrl publish ok.")
    
    def control_process(self, left_hand_array_in, right_hand_array_in, left_hand_state_array, right_hand_state_array,
                              dual_hand_data_lock = None, dual_hand_state_array_out = None, dual_hand_action_array_out = None, xr_motion_data_ready_in = None):
        self.running = True

        left_q_target  = np.full(Dex3_Num_Motors, 0)
        right_q_target = np.full(Dex3_Num_Motors, 0)

        q = 0.0
        dq = 0.0
        tau = 0.0
        kp = 1.5
        kd = 0.2

        # initialize dex3-1's left hand cmd msg
        self.left_msg  = unitree_hg_msg_dds__HandCmd_()
        for id in Dex3_1_Left_JointIndex:
            ris_mode = self._RIS_Mode(id = id, status = 0x01)
            motor_mode = ris_mode._mode_to_uint8()
            self.left_msg.motor_cmd[id].mode = motor_mode
            self.left_msg.motor_cmd[id].q    = q
            self.left_msg.motor_cmd[id].dq   = dq
            self.left_msg.motor_cmd[id].tau  = tau
            self.left_msg.motor_cmd[id].kp   = kp
            self.left_msg.motor_cmd[id].kd   = kd

        # initialize dex3-1's right hand cmd msg
        self.right_msg = unitree_hg_msg_dds__HandCmd_()
        for id in Dex3_1_Right_JointIndex:
            ris_mode = self._RIS_Mode(id = id, status = 0x01)
            motor_mode = ris_mode._mode_to_uint8()
            self.right_msg.motor_cmd[id].mode = motor_mode  
            self.right_msg.motor_cmd[id].q    = q
            self.right_msg.motor_cmd[id].dq   = dq
            self.right_msg.motor_cmd[id].tau  = tau
            self.right_msg.motor_cmd[id].kp   = kp
            self.right_msg.motor_cmd[id].kd   = kd  

        try:
            while self.running:
                start_time = time.time()
                # get dual hand state
                with left_hand_array_in.get_lock():
                    left_hand_data  = np.array(left_hand_array_in[:]).reshape(25, 3).copy()
                with right_hand_array_in.get_lock():
                    right_hand_data = np.array(right_hand_array_in[:]).reshape(25, 3).copy()
                if xr_motion_data_ready_in is not None:
                    with xr_motion_data_ready_in.get_lock():
                        xr_motion_data_ready = xr_motion_data_ready_in.value
                else:
                    xr_motion_data_ready = True

                # Read left and right q_state from shared arrays
                state_data = np.concatenate((np.array(left_hand_state_array[:]), np.array(right_hand_state_array[:])))

                if xr_motion_data_ready:
                    ref_left_value = left_hand_data[self.hand_retargeting.left_indices[1,:]] - left_hand_data[self.hand_retargeting.left_indices[0,:]]
                    ref_right_value = right_hand_data[self.hand_retargeting.right_indices[1,:]] - right_hand_data[self.hand_retargeting.right_indices[0,:]]

                    left_q_target  = self.hand_retargeting.left_retargeting.retarget(ref_left_value)[self.hand_retargeting.left_dex_retargeting_to_hardware]
                    right_q_target = self.hand_retargeting.right_retargeting.retarget(ref_right_value)[self.hand_retargeting.right_dex_retargeting_to_hardware]

                # get dual hand action
                action_data = np.concatenate((left_q_target, right_q_target))    
                if dual_hand_state_array_out and dual_hand_action_array_out:
                    with dual_hand_data_lock:
                        dual_hand_state_array_out[:] = state_data
                        dual_hand_action_array_out[:] = action_data

                self.ctrl_dual_hand(left_q_target, right_q_target)
                current_time = time.time()
                time_elapsed = current_time - start_time
                sleep_time = max(0, (1 / self.fps) - time_elapsed)
                time.sleep(sleep_time)
        finally:
            logger_mp.info("Dex3_1_Controller has been closed.")

class Dex3_1_Left_JointIndex(IntEnum):
    kLeftHandThumb0 = 0
    kLeftHandThumb1 = 1
    kLeftHandThumb2 = 2
    kLeftHandMiddle0 = 3
    kLeftHandMiddle1 = 4
    kLeftHandIndex0 = 5
    kLeftHandIndex1 = 6

class Dex3_1_Right_JointIndex(IntEnum):
    kRightHandThumb0 = 0
    kRightHandThumb1 = 1
    kRightHandThumb2 = 2
    kRightHandMiddle0 = 3
    kRightHandMiddle1 = 4
    kRightHandIndex0 = 5
    kRightHandIndex1 = 6


class Dex3_1_Controller_MetaQuest3:
    """Control two Dex3-1 hands with Meta Quest 3 Touch controllers.

    Each Quest controller supplies two analogue values for its corresponding
    robot hand. The index trigger bends the Dex3 index finger, the grip
    (squeeze) input bends the middle finger, and the thumb automatically moves
    into an opposed pose between those two fingers.

    ``triggerValue`` follows :class:`televuer.TeleData` semantics: 10.0 is
    released and 0.0 is fully pressed. ``squeezeValue`` uses the usual 0.0 to
    1.0 range. Commands are clipped to the local Dex3 URDF bounds and
    rate-limited before being published.
    """

    DEFAULT_MAX_JOINT_SPEED = 2.0
    MAX_CONTROL_DT = 0.1
    THUMB_STEERING_RANGE = 0.35
    THUMB_OPPOSITION = 0.85
    THUMB_FLEXION_RANGE = 0.10
    FINGER_PROXIMAL_RANGE = 0.80
    FINGER_DISTAL_RANGE = 0.90

    def __init__(self, left_trigger_in, left_squeeze_in, right_trigger_in, right_squeeze_in,
                       dual_hand_data_lock=None, dual_hand_state_array_out=None,
                       dual_hand_action_array_out=None, fps=100.0, simulation_mode=False,
                       xr_motion_data_ready_in=None, max_joint_speed=DEFAULT_MAX_JOINT_SPEED,
                       controller_input_data_lock=None, controller_input_timestamp_in=None,
                       input_timeout=0.5, state_timeout=0.5, dds_timeout=5.0,
                       max_tracking_error=0.25):
        """Create the Quest-to-Dex3 controller and start its control thread.

        The four analogue inputs and the optional timestamps are shared
        ``multiprocessing.Value`` objects. Output arrays contain seven
        left-hand and seven right-hand values in canonical DDS motor order.
        """
        logger_mp.info("Initialize Dex3_1_Controller_MetaQuest3...")

        fps = self._finite_float(fps, 0.0)
        max_joint_speed = self._finite_float(max_joint_speed, 0.0)
        input_timeout = self._finite_float(input_timeout, 0.0)
        state_timeout = self._finite_float(state_timeout, 0.0)
        dds_timeout = self._finite_float(dds_timeout, 0.0)
        max_tracking_error = self._finite_float(max_tracking_error, 0.0)
        for name, value in (
            ("fps", fps),
            ("max_joint_speed", max_joint_speed),
            ("input_timeout", input_timeout),
            ("state_timeout", state_timeout),
            ("dds_timeout", dds_timeout),
            ("max_tracking_error", max_tracking_error),
        ):
            if value <= 0:
                raise ValueError(f"{name} must be a finite value greater than zero.")

        self.fps = fps
        self.simulation_mode = simulation_mode
        self.max_joint_speed = max_joint_speed
        self.input_timeout = input_timeout
        self.state_timeout = state_timeout
        self.max_tracking_error = max_tracking_error
        self.controller_input_data_lock = controller_input_data_lock
        self.controller_input_timestamp_in = controller_input_timestamp_in

        self._stop_event = threading.Event()
        self._hand_state_ready = threading.Event()
        self._error_lock = threading.Lock()
        self._publish_lock = threading.Lock()
        self._left_state_timestamp = 0.0
        self._right_state_timestamp = 0.0
        self._subscriber_error = None
        self._control_error = None
        self._disable_error = None
        self._motors_disabled = threading.Event()
        self._closed = False
        self.subscribe_state_thread = None
        self.hand_control_thread = None

        # Use the same DDS transport as the hand-tracking Dex3 controller.
        self.LeftHandCmb_publisher = ChannelPublisher(kTopicDex3LeftCommand, HandCmd_)
        self.LeftHandCmb_publisher.Init()
        self.RightHandCmb_publisher = ChannelPublisher(kTopicDex3RightCommand, HandCmd_)
        self.RightHandCmb_publisher.Init()

        self.LeftHandState_subscriber = ChannelSubscriber(kTopicDex3LeftState, HandState_)
        self.LeftHandState_subscriber.Init()
        self.RightHandState_subscriber = ChannelSubscriber(kTopicDex3RightState, HandState_)
        self.RightHandState_subscriber.Init()

        self.left_hand_state_array = Array('d', Dex3_Num_Motors, lock=True)
        self.right_hand_state_array = Array('d', Dex3_Num_Motors, lock=True)

        self.subscribe_state_thread = threading.Thread(target=self._subscribe_hand_state, daemon=True)
        self.subscribe_state_thread.start()

        try:
            # An explicit event also accepts a valid all-zero state from simulation.
            wait_for_dds(
                lambda: self._hand_state_ready.is_set() or self._subscriber_failed(),
                "Dex3_1_Controller_MetaQuest3",
                timeout=dds_timeout,
            )
            self.raise_if_failed(check_control_thread=False)
        except Exception:
            self._stop_event.set()
            self.subscribe_state_thread.join(timeout=1.0)
            self._close_dds_channels()
            raise

        # A thread keeps DDS objects in the process where they were created and
        # provides deterministic shutdown without abruptly killing a daemon.
        self.hand_control_thread = threading.Thread(
            target=self.control_process,
            args=(left_trigger_in, left_squeeze_in, right_trigger_in, right_squeeze_in,
                  self.left_hand_state_array, self.right_hand_state_array,
                  dual_hand_data_lock, dual_hand_state_array_out,
                  dual_hand_action_array_out, xr_motion_data_ready_in),
            daemon=True,
            name="dex3-meta-quest-control",
        )
        self.hand_control_thread.start()

        logger_mp.info(
            "Meta Quest 3 Dex3 mapping: trigger=index, grip=middle, thumb=automatic opposition."
        )
        logger_mp.info("Initialize Dex3_1_Controller_MetaQuest3 OK!")

    def _subscribe_hand_state(self):
        """Continuously copy the latest DDS motor states into shared arrays."""
        left_ready = False
        right_ready = False

        try:
            while not self._stop_event.is_set():
                left_hand_msg = self.LeftHandState_subscriber.Read()
                right_hand_msg = self.RightHandState_subscriber.Read()
                now = time.monotonic()

                if left_hand_msg is not None:
                    left_state = np.array([
                        left_hand_msg.motor_state[motor_id].q
                        for motor_id in Dex3_1_Left_JointIndex
                    ], dtype=float)
                    if np.all(np.isfinite(left_state)):
                        with self.left_hand_state_array.get_lock():
                            self.left_hand_state_array[:] = left_state
                            self._left_state_timestamp = now
                        left_ready = True
                    else:
                        logger_mp.warning("[Dex3_1_Controller_MetaQuest3] Ignoring non-finite left DDS state.")

                if right_hand_msg is not None:
                    right_state = np.array([
                        right_hand_msg.motor_state[motor_id].q
                        for motor_id in Dex3_1_Right_JointIndex
                    ], dtype=float)
                    if np.all(np.isfinite(right_state)):
                        with self.right_hand_state_array.get_lock():
                            self.right_hand_state_array[:] = right_state
                            self._right_state_timestamp = now
                        right_ready = True
                    else:
                        logger_mp.warning("[Dex3_1_Controller_MetaQuest3] Ignoring non-finite right DDS state.")

                if left_ready and right_ready:
                    self._hand_state_ready.set()

                self._stop_event.wait(0.002)
        except Exception as error:
            with self._error_lock:
                self._subscriber_error = error
            self._stop_event.set()
            logger_mp.exception("Dex3 state subscriber stopped unexpectedly.")

    def _subscriber_failed(self):
        """Return whether the DDS subscriber thread has reported an error."""
        with self._error_lock:
            return self._subscriber_error is not None

    def _read_state_snapshot(self):
        """Read each motor vector together with its matching DDS timestamp."""
        with self.left_hand_state_array.get_lock():
            left_state = np.array(self.left_hand_state_array[:], dtype=float)
            left_timestamp = self._left_state_timestamp
        with self.right_hand_state_array.get_lock():
            right_state = np.array(self.right_hand_state_array[:], dtype=float)
            right_timestamp = self._right_state_timestamp
        return left_state, right_state, left_timestamp, right_timestamp

    @staticmethod
    def _finite_float(value, default):
        """Return a finite float or a safe released-input default."""
        try:
            value = float(value)
        except (TypeError, ValueError, OverflowError):
            return float(default)
        return value if np.isfinite(value) else float(default)

    @classmethod
    def _timestamp_is_fresh(cls, timestamp, now, timeout):
        """Return true only for a recent finite monotonic timestamp."""
        timestamp = cls._finite_float(timestamp, 0.0)
        now = cls._finite_float(now, 0.0)
        timeout = cls._finite_float(timeout, 0.0)
        age = now - timestamp
        return timestamp > 0.0 and timeout > 0.0 and 0.0 <= age <= timeout

    @staticmethod
    def _read_shared_value(shared_value, default):
        """Read a multiprocessing.Value, accepting ``None`` as a default."""
        if shared_value is None:
            return default
        with shared_value.get_lock():
            return shared_value.value

    def _read_controller_snapshot(self, left_trigger_in, left_squeeze_in,
                                  right_trigger_in, right_squeeze_in):
        """Atomically read the four copied analogue values and their timestamp."""
        def read_values():
            return (
                self._read_shared_value(left_trigger_in, 10.0),
                self._read_shared_value(left_squeeze_in, 0.0),
                self._read_shared_value(right_trigger_in, 10.0),
                self._read_shared_value(right_squeeze_in, 0.0),
                self._read_shared_value(self.controller_input_timestamp_in, 0.0),
            )

        if self.controller_input_data_lock is None:
            return read_values()
        with self.controller_input_data_lock:
            return read_values()

    @staticmethod
    def _sanitize_joint_vector(value, q_min, q_max, fallback):
        """Replace non-finite motor values and clip the vector to URDF bounds."""
        value = np.asarray(value, dtype=float)
        fallback = np.asarray(fallback, dtype=float)
        if value.shape != (Dex3_Num_Motors,) or fallback.shape != (Dex3_Num_Motors,):
            raise ValueError(f"Dex3 joint vectors must contain {Dex3_Num_Motors} values.")
        safe_value = np.where(np.isfinite(value), value, fallback)
        safe_value = np.where(np.isfinite(safe_value), safe_value, 0.0)
        return np.clip(safe_value, q_min, q_max)

    @classmethod
    def _single_hand_target(cls, trigger_value, squeeze_value, is_left):
        """Map one Quest Touch controller to one seven-joint Dex3 target."""
        trigger_value = cls._finite_float(trigger_value, 10.0)
        squeeze_value = cls._finite_float(squeeze_value, 0.0)

        # TeleData reverses the trigger scale to match pinch-distance semantics.
        index_amount = np.clip((10.0 - trigger_value) / 10.0, 0.0, 1.0)
        middle_amount = np.clip(squeeze_value, 0.0, 1.0)
        thumb_amount = max(index_amount, middle_amount)

        # Thumb0 aims the opposed thumb toward the finger being commanded.
        thumb_steering = cls.THUMB_STEERING_RANGE * (middle_amount - index_amount)
        mirror = 1.0 if is_left else -1.0
        flexion = -1.0 if is_left else 1.0

        target = np.array([
            thumb_steering,
            mirror * cls.THUMB_OPPOSITION * thumb_amount,
            mirror * cls.THUMB_FLEXION_RANGE * thumb_amount,
            flexion * cls.FINGER_PROXIMAL_RANGE * middle_amount,
            flexion * cls.FINGER_DISTAL_RANGE * middle_amount,
            flexion * cls.FINGER_PROXIMAL_RANGE * index_amount,
            flexion * cls.FINGER_DISTAL_RANGE * index_amount,
        ], dtype=float)

        q_min = DEX3_LEFT_Q_MIN if is_left else DEX3_RIGHT_Q_MIN
        q_max = DEX3_LEFT_Q_MAX if is_left else DEX3_RIGHT_Q_MAX
        return np.clip(target, q_min, q_max)

    @classmethod
    def controller_values_to_targets(cls, left_trigger_value, left_squeeze_value,
                                           right_trigger_value, right_squeeze_value):
        """Return left and right Dex3 targets for one Meta Quest input sample."""
        left_target = cls._single_hand_target(left_trigger_value, left_squeeze_value, True)
        right_target = cls._single_hand_target(right_trigger_value, right_squeeze_value, False)
        return left_target, right_target

    @staticmethod
    def _limit_target_step(current, desired, max_delta, q_min, q_max,
                           measured=None, max_tracking_error=None):
        """Rate-limit a command and cap its error from measured position."""
        current = np.asarray(current, dtype=float)
        desired = np.asarray(desired, dtype=float)
        tracking_min = None
        tracking_max = None
        if measured is not None and max_tracking_error is not None:
            measured = np.asarray(measured, dtype=float)
            tracking_min = measured - max_tracking_error
            tracking_max = measured + max_tracking_error
            reachable_min = current - max_delta
            reachable_max = current + max_delta
            if np.any(reachable_max < tracking_min) or np.any(reachable_min > tracking_max):
                raise RuntimeError(
                    "Dex3 command and measured position differ beyond the recoverable tracking window."
                )
            desired = np.clip(desired, tracking_min, tracking_max)
        step = np.clip(desired - current, -max_delta, max_delta)
        limited = current + step
        if tracking_min is not None:
            # A stale prior target may already be outside the tracking window;
            # clamp the command itself, not only the newly requested target.
            limited = np.clip(limited, tracking_min, tracking_max)
        return np.clip(limited, q_min, q_max)

    @staticmethod
    def _create_hand_cmd(joint_indices, timeout=False):
        """Create and configure one Dex3 DDS command message."""
        msg = unitree_hg_msg_dds__HandCmd_()
        for motor_id in joint_indices:
            ris_mode = Dex3_1_Controller._RIS_Mode(
                id=motor_id,
                status=0x01,
                timeout=int(timeout),
            )
            msg.motor_cmd[motor_id].mode = ris_mode._mode_to_uint8()
            msg.motor_cmd[motor_id].q = 0.0
            msg.motor_cmd[motor_id].dq = 0.0
            msg.motor_cmd[motor_id].tau = 0.0
            msg.motor_cmd[motor_id].kp = 0.0 if timeout else 1.5
            msg.motor_cmd[motor_id].kd = 0.0 if timeout else 0.2
        return msg

    def ctrl_dual_hand(self, left_q_target, right_q_target):
        """Publish target positions for all seven motors of both Dex3 hands."""
        with self._publish_lock:
            for idx, motor_id in enumerate(Dex3_1_Left_JointIndex):
                self.left_msg.motor_cmd[motor_id].q = float(left_q_target[idx])
            for idx, motor_id in enumerate(Dex3_1_Right_JointIndex):
                self.right_msg.motor_cmd[motor_id].q = float(right_q_target[idx])

            errors = self._write_both_hands(self.left_msg, self.right_msg)
        if errors:
            raise RuntimeError("; ".join(errors.values()))

    def _write_both_hands(self, left_message, right_message, left_enabled=True, right_enabled=True):
        """Attempt both DDS writes independently and return human-readable errors."""
        errors = {}
        for hand_name, enabled, publisher, message in (
            ("left", left_enabled, self.LeftHandCmb_publisher, left_message),
            ("right", right_enabled, self.RightHandCmb_publisher, right_message),
        ):
            if not enabled:
                continue
            try:
                result = publisher.Write(message)
                if result is False:
                    errors[hand_name] = f"Dex3 {hand_name} DDS publisher returned False"
            except Exception as error:
                errors[hand_name] = f"Dex3 {hand_name} DDS publish failed: {error}"
        return errors

    def _disable_hands(self, retries=3, retry_interval=0.02):
        """Publish and verify timeout commands independently for both hands."""
        left_disable = self._create_hand_cmd(Dex3_1_Left_JointIndex, timeout=True)
        right_disable = self._create_hand_cmd(Dex3_1_Right_JointIndex, timeout=True)
        left_done = False
        right_done = False
        last_errors = {}

        for attempt in range(retries):
            with self._publish_lock:
                last_errors = self._write_both_hands(
                    left_disable,
                    right_disable,
                    left_enabled=not left_done,
                    right_enabled=not right_done,
                )
            left_done = left_done or "left" not in last_errors
            right_done = right_done or "right" not in last_errors
            if left_done and right_done:
                self._motors_disabled.set()
                with self._error_lock:
                    self._disable_error = None
                return
            if attempt + 1 < retries:
                time.sleep(retry_interval)

        error = RuntimeError(
            "Failed to publish Dex3 timeout commands after retries: "
            + "; ".join(last_errors.values())
        )
        with self._error_lock:
            self._disable_error = error
        raise error

    def raise_if_failed(self, check_control_thread=True):
        """Raise a main-thread error if either background worker failed."""
        with self._error_lock:
            subscriber_error = self._subscriber_error
            control_error = self._control_error
        if subscriber_error is not None:
            raise RuntimeError("Dex3 DDS state subscriber failed.") from subscriber_error
        if control_error is not None:
            raise RuntimeError("Dex3 Meta Quest control thread failed.") from control_error
        if (check_control_thread and self.hand_control_thread is not None
                and not self._stop_event.is_set()
                and not self.hand_control_thread.is_alive()):
            raise RuntimeError("Dex3 Meta Quest control thread stopped unexpectedly.")

    def close(self, join_timeout=2.0):
        """Stop workers and send explicit timeout/disable commands to Dex3."""
        if self._closed:
            return
        self._stop_event.set()

        current_thread = threading.current_thread()
        if self.hand_control_thread is not None and self.hand_control_thread is not current_thread:
            self.hand_control_thread.join(timeout=join_timeout)
        if self.subscribe_state_thread is not None and self.subscribe_state_thread is not current_thread:
            self.subscribe_state_thread.join(timeout=min(join_timeout, 1.0))

        if self.hand_control_thread is not None and self.hand_control_thread.is_alive():
            raise RuntimeError("Dex3 control thread did not stop within the shutdown timeout.")

        if not self._motors_disabled.is_set():
            self._disable_hands()

        self._close_dds_channels()
        self._closed = True
        logger_mp.info("Dex3_1_Controller_MetaQuest3 closed and motors timed out.")

    def _close_dds_channels(self):
        """Release all Dex3 DDS readers and writers independently."""
        for channel_name, channel in (
            ("left command", self.LeftHandCmb_publisher),
            ("right command", self.RightHandCmb_publisher),
            ("left state", self.LeftHandState_subscriber),
            ("right state", self.RightHandState_subscriber),
        ):
            try:
                channel.Close()
            except Exception as error:
                logger_mp.warning(f"Failed to close Dex3 {channel_name} channel: {error}")

    @staticmethod
    def _copy_output_arrays(data_lock, state_out, action_out, state_data, action_data):
        """Copy state/action data with the optional caller-provided lock."""
        if state_out is None or action_out is None:
            return
        if data_lock is None:
            state_out[:] = state_data
            action_out[:] = action_data
            return
        with data_lock:
            state_out[:] = state_data
            action_out[:] = action_data

    def control_process(self, left_trigger_in, left_squeeze_in, right_trigger_in, right_squeeze_in,
                              left_hand_state_array, right_hand_state_array,
                              dual_hand_data_lock=None, dual_hand_state_array_out=None,
                              dual_hand_action_array_out=None, xr_motion_data_ready_in=None):
        """Read Quest inputs, build safe targets, and publish at ``self.fps``."""
        self.left_msg = self._create_hand_cmd(Dex3_1_Left_JointIndex)
        self.right_msg = self._create_hand_cmd(Dex3_1_Right_JointIndex)

        left_q_target, right_q_target, _, _ = self._read_state_snapshot()
        left_q_target = self._sanitize_joint_vector(
            left_q_target, DEX3_LEFT_Q_MIN, DEX3_LEFT_Q_MAX, np.zeros(Dex3_Num_Motors)
        )
        right_q_target = self._sanitize_joint_vector(
            right_q_target, DEX3_RIGHT_Q_MIN, DEX3_RIGHT_Q_MAX, np.zeros(Dex3_Num_Motors)
        )

        last_cycle_time = time.monotonic()
        input_was_fresh = False

        try:
            while not self._stop_event.is_set():
                cycle_start = time.monotonic()
                dt = np.clip(cycle_start - last_cycle_time, 0.0, self.MAX_CONTROL_DT)
                last_cycle_time = cycle_start

                (left_trigger_value, left_squeeze_value,
                 right_trigger_value, right_squeeze_value,
                 controller_timestamp) = self._read_controller_snapshot(
                    left_trigger_in,
                    left_squeeze_in,
                    right_trigger_in,
                    right_squeeze_in,
                )

                (left_state, right_state,
                 left_state_timestamp, right_state_timestamp) = self._read_state_snapshot()
                left_state = self._sanitize_joint_vector(
                    left_state, DEX3_LEFT_Q_MIN, DEX3_LEFT_Q_MAX, left_q_target
                )
                right_state = self._sanitize_joint_vector(
                    right_state, DEX3_RIGHT_Q_MIN, DEX3_RIGHT_Q_MAX, right_q_target
                )

                xr_motion_data_ready = bool(
                    self._read_shared_value(xr_motion_data_ready_in, True)
                )
                if self.controller_input_timestamp_in is None:
                    controller_input_fresh = xr_motion_data_ready
                else:
                    controller_input_fresh = self._timestamp_is_fresh(
                        controller_timestamp,
                        cycle_start,
                        self.input_timeout,
                    )

                state_is_fresh = (
                    self._timestamp_is_fresh(
                        left_state_timestamp, cycle_start, self.state_timeout
                    )
                    and self._timestamp_is_fresh(
                        right_state_timestamp, cycle_start, self.state_timeout
                    )
                )
                if not state_is_fresh:
                    raise TimeoutError(
                        "Dex3 DDS state became stale; stopping hand commands."
                    )

                input_is_fresh = xr_motion_data_ready and controller_input_fresh
                if input_is_fresh and not input_was_fresh:
                    logger_mp.info("Dex3 Meta Quest controller input is active.")
                elif input_was_fresh and not input_is_fresh:
                    logger_mp.warning(
                        "Dex3 Meta Quest input is stale; holding the measured hand pose."
                    )
                input_was_fresh = input_is_fresh

                if input_is_fresh:
                    left_desired, right_desired = self.controller_values_to_targets(
                        left_trigger_value, left_squeeze_value,
                        right_trigger_value, right_squeeze_value,
                    )
                    max_delta = self.max_joint_speed * dt
                    left_q_target = self._limit_target_step(
                        left_q_target, left_desired, max_delta,
                        DEX3_LEFT_Q_MIN, DEX3_LEFT_Q_MAX,
                        measured=left_state,
                        max_tracking_error=self.max_tracking_error,
                    )
                    right_q_target = self._limit_target_step(
                        right_q_target, right_desired, max_delta,
                        DEX3_RIGHT_Q_MIN, DEX3_RIGHT_Q_MAX,
                        measured=right_state,
                        max_tracking_error=self.max_tracking_error,
                    )
                else:
                    # Before the first event or after tracking loss, hold the
                    # latest measured pose without bypassing the speed limit.
                    max_delta = self.max_joint_speed * dt
                    left_q_target = self._limit_target_step(
                        left_q_target, left_state, max_delta,
                        DEX3_LEFT_Q_MIN, DEX3_LEFT_Q_MAX,
                        measured=left_state,
                        max_tracking_error=self.max_tracking_error,
                    )
                    right_q_target = self._limit_target_step(
                        right_q_target, right_state, max_delta,
                        DEX3_RIGHT_Q_MIN, DEX3_RIGHT_Q_MAX,
                        measured=right_state,
                        max_tracking_error=self.max_tracking_error,
                    )

                state_data = np.concatenate((left_state, right_state))
                action_data = np.concatenate((left_q_target, right_q_target))
                self._copy_output_arrays(
                    dual_hand_data_lock,
                    dual_hand_state_array_out,
                    dual_hand_action_array_out,
                    state_data,
                    action_data,
                )

                if self._stop_event.is_set():
                    break
                self.ctrl_dual_hand(left_q_target, right_q_target)

                elapsed = time.monotonic() - cycle_start
                self._stop_event.wait(max(0.0, (1.0 / self.fps) - elapsed))
        except Exception as error:
            with self._error_lock:
                self._control_error = error
            self._stop_event.set()
            logger_mp.exception("Dex3 Meta Quest control thread stopped unexpectedly.")
        finally:
            try:
                self._disable_hands()
            except Exception:
                logger_mp.exception("Failed to publish Dex3 timeout commands during shutdown.")
            logger_mp.info("Dex3_1_Controller_MetaQuest3 control thread has stopped.")


kTopicGripperLeftCommand = "rt/dex1/left/cmd"
kTopicGripperLeftState = "rt/dex1/left/state"
kTopicGripperRightCommand = "rt/dex1/right/cmd"
kTopicGripperRightState = "rt/dex1/right/state"

class Dex1_1_Gripper_Controller:
    def __init__(self, left_gripper_value_in, right_gripper_value_in, dual_gripper_data_lock = None, dual_gripper_state_out = None, dual_gripper_action_out = None, 
                       filter = True, fps = 200.0, Unit_Test = False, simulation_mode = False, xr_motion_data_ready_in = None):
        """
        [note] A *_array type parameter requires using a multiprocessing Array, because it needs to be passed to the internal child process

        left_gripper_value_in: [input] Left ctrl data (required from XR device) to control_thread

        right_gripper_value_in: [input] Right ctrl data (required from XR device) to control_thread

        dual_gripper_data_lock: Data synchronization lock for dual_gripper_state_array and dual_gripper_action_array

        dual_gripper_state_out: [output] Return left(1), right(1) gripper motor state

        dual_gripper_action_out: [output] Return left(1), right(1) gripper motor action

        fps: Control frequency

        Unit_Test: Whether to enable unit testing

        simulation_mode: Whether to use simulation mode (default is False, which means using real robot)
        """

        logger_mp.info("Initialize Dex1_1_Gripper_Controller...")

        self.fps = fps
        self.Unit_Test = Unit_Test
        self.gripper_sub_ready = False
        self.simulation_mode = simulation_mode
        
        if filter and not self.simulation_mode:
            self.smooth_filter = WeightedMovingFilter(np.array([0.5, 0.3, 0.2]), 2)
        else:
            self.smooth_filter = None
 
        # initialize handcmd publisher and handstate subscriber
        self.LeftGripperCmb_publisher = ChannelPublisher(kTopicGripperLeftCommand, MotorCmds_)
        self.LeftGripperCmb_publisher.Init()
        self.RightGripperCmb_publisher = ChannelPublisher(kTopicGripperRightCommand, MotorCmds_)
        self.RightGripperCmb_publisher.Init()

        self.LeftGripperState_subscriber = ChannelSubscriber(kTopicGripperLeftState, MotorStates_)
        self.LeftGripperState_subscriber.Init()
        self.RightGripperState_subscriber = ChannelSubscriber(kTopicGripperRightState, MotorStates_)
        self.RightGripperState_subscriber.Init()

        # Shared Arrays for gripper states
        self.left_gripper_state_value = Value('d', 0.0, lock=True)
        self.right_gripper_state_value = Value('d', 0.0, lock=True)

        # initialize subscribe thread
        self.subscribe_state_thread = threading.Thread(target=self._subscribe_gripper_state)
        self.subscribe_state_thread.daemon = True
        self.subscribe_state_thread.start()

        while not self.gripper_sub_ready:
            time.sleep(0.01)
            logger_mp.warning("[Dex1_1_Gripper_Controller] Waiting to subscribe dds...")
        logger_mp.info("[Dex1_1_Gripper_Controller] Subscribe dds ok.")

        self.gripper_control_thread = threading.Thread(target=self.control_thread, args=(left_gripper_value_in, right_gripper_value_in, self.left_gripper_state_value, self.right_gripper_state_value,
                                                                                         dual_gripper_data_lock, dual_gripper_state_out, dual_gripper_action_out, xr_motion_data_ready_in))
        self.gripper_control_thread.daemon = True
        self.gripper_control_thread.start()

        logger_mp.info("Initialize Dex1_1_Gripper_Controller OK!")

    def _subscribe_gripper_state(self):
        while True:
            left_gripper_msg  = self.LeftGripperState_subscriber.Read()
            right_gripper_msg  = self.RightGripperState_subscriber.Read()
            if left_gripper_msg is not None and right_gripper_msg is not None:
                self.left_gripper_state_value.value = left_gripper_msg.states[0].q
                self.right_gripper_state_value.value = right_gripper_msg.states[0].q
                self.gripper_sub_ready = True
            time.sleep(0.002)
    
    def ctrl_dual_gripper(self, dual_gripper_action):
        """set current left, right gripper motor cmd target q"""
        self.left_gripper_msg.cmds[0].q  = dual_gripper_action[0]
        self.right_gripper_msg.cmds[0].q = dual_gripper_action[1]

        self.LeftGripperCmb_publisher.Write(self.left_gripper_msg)
        self.RightGripperCmb_publisher.Write(self.right_gripper_msg)
        # logger_mp.debug("gripper ctrl publish ok.")
    
    def control_thread(self, left_gripper_value_in, right_gripper_value_in, left_gripper_state_value, right_gripper_state_value, dual_hand_data_lock = None, 
                             dual_gripper_state_out = None, dual_gripper_action_out = None, xr_motion_data_ready_in = None):
        self.running = True
        DELTA_GRIPPER_CMD = 0.18     # The motor rotates 5.4 radians, the clamping jaw slide open 9 cm, so 0.6 rad <==> 1 cm, 0.18 rad <==> 3 mm
        THUMB_INDEX_DISTANCE_MIN = 5.0
        THUMB_INDEX_DISTANCE_MAX = 7.0
        LEFT_MAPPED_MIN  = 0.0           # The minimum initial motor position when the gripper closes at startup.
        RIGHT_MAPPED_MIN = 0.0           # The minimum initial motor position when the gripper closes at startup.
        # The maximum initial motor position when the gripper closes before calibration (with the rail stroke calculated as 0.6 cm/rad * 9 rad = 5.4 cm).
        LEFT_MAPPED_MAX = LEFT_MAPPED_MIN + 5.40 
        RIGHT_MAPPED_MAX = RIGHT_MAPPED_MIN + 5.40
        left_target_action  = (LEFT_MAPPED_MAX - LEFT_MAPPED_MIN) / 2.0
        right_target_action = (RIGHT_MAPPED_MAX - RIGHT_MAPPED_MIN) / 2.0

        dq = 0.0
        tau = 0.0
        kp = 5.00
        kd = 0.05
        # initialize gripper cmd msg
        self.left_gripper_msg  = MotorCmds_()
        self.left_gripper_msg.cmds = [unitree_go_msg_dds__MotorCmd_()]
        self.right_gripper_msg = MotorCmds_()
        self.right_gripper_msg.cmds = [unitree_go_msg_dds__MotorCmd_()]

        self.left_gripper_msg.cmds[0].dq  = dq
        self.left_gripper_msg.cmds[0].tau = tau
        self.left_gripper_msg.cmds[0].kp  = kp
        self.left_gripper_msg.cmds[0].kd  = kd

        self.right_gripper_msg.cmds[0].dq  = dq
        self.right_gripper_msg.cmds[0].tau = tau
        self.right_gripper_msg.cmds[0].kp  = kp
        self.right_gripper_msg.cmds[0].kd  = kd
        try:
            while self.running:
                start_time = time.time()
                # get dual hand skeletal point state from XR device
                with left_gripper_value_in.get_lock():
                    left_gripper_value  = left_gripper_value_in.value
                with right_gripper_value_in.get_lock():
                    right_gripper_value = right_gripper_value_in.value
                if xr_motion_data_ready_in is not None:
                    with xr_motion_data_ready_in.get_lock():
                        xr_motion_data_ready = xr_motion_data_ready_in.value
                else:
                    xr_motion_data_ready = True
                # get current dual gripper motor state
                dual_gripper_state = np.array([left_gripper_state_value.value, right_gripper_state_value.value])

                if xr_motion_data_ready:
                    # Linear mapping from [0, THUMB_INDEX_DISTANCE_MAX] to gripper action range
                    left_target_action  = np.interp(left_gripper_value, [THUMB_INDEX_DISTANCE_MIN, THUMB_INDEX_DISTANCE_MAX], [LEFT_MAPPED_MIN, LEFT_MAPPED_MAX])
                    right_target_action = np.interp(right_gripper_value, [THUMB_INDEX_DISTANCE_MIN, THUMB_INDEX_DISTANCE_MAX], [RIGHT_MAPPED_MIN, RIGHT_MAPPED_MAX])
                else:
                    left_target_action = dual_gripper_state[0]
                    right_target_action = dual_gripper_state[1]
                # clip dual gripper action to avoid overflow
                if not self.simulation_mode:
                    left_actual_action  = np.clip(left_target_action,  dual_gripper_state[0] - DELTA_GRIPPER_CMD, dual_gripper_state[0] + DELTA_GRIPPER_CMD) 
                    right_actual_action = np.clip(right_target_action, dual_gripper_state[1] - DELTA_GRIPPER_CMD, dual_gripper_state[1] + DELTA_GRIPPER_CMD)
                else:
                    left_actual_action  = left_target_action
                    right_actual_action = right_target_action
                dual_gripper_action = np.array([left_actual_action, right_actual_action])

                if self.smooth_filter:
                    self.smooth_filter.add_data(dual_gripper_action)
                    dual_gripper_action = self.smooth_filter.filtered_data

                if dual_gripper_state_out and dual_gripper_action_out:
                    with dual_hand_data_lock:
                        dual_gripper_state_out[:] = dual_gripper_state - np.array([LEFT_MAPPED_MIN, RIGHT_MAPPED_MIN])
                        dual_gripper_action_out[:] = dual_gripper_action - np.array([LEFT_MAPPED_MIN, RIGHT_MAPPED_MIN])

                self.ctrl_dual_gripper(dual_gripper_action)
                current_time = time.time()
                time_elapsed = current_time - start_time
                sleep_time = max(0, (1 / self.fps) - time_elapsed)
                time.sleep(sleep_time)
        finally:
            logger_mp.info("Dex1_1_Gripper_Controller has been closed.")

class Gripper_JointIndex(IntEnum):
    kGripper = 0


if __name__ == "__main__":
    import argparse
    from televuer import TeleVuerWrapper
    from teleimager import ImageClient

    parser = argparse.ArgumentParser()
    parser.add_argument('--xr-mode', type=str, choices=['hand', 'controller'], default='hand', help='Select XR device tracking source')
    parser.add_argument('--ee', type=str, choices=['dex1', 'dex3', 'inspire1', 'brainco'], help='Select end effector controller')
    args = parser.parse_args()
    logger_mp.info(f"args:{args}\n")

    ChannelFactoryInitialize(1) # 0 for real robot, 1 for simulation
    
    # image client
    img_client = ImageClient(host='127.0.0.1') #host='192.168.123.164'
    if not img_client.has_head_cam():
        logger_mp.error("Head camera is required. Please enable head camera on the image server side.")
    head_img_shape = img_client.get_head_shape()
    tv_binocular = img_client.head_is_binocular()

    # television: obtain hand pose data from the XR device and transmit the robot's head camera image to the XR device.
    tv_wrapper = TeleVuerWrapper(binocular=tv_binocular, use_hand_tracking=args.xr_mode == "hand", img_shape=head_img_shape, return_hand_rot_data = False)

# end-effector
    if args.ee == "dex3":
        left_hand_pos_array = Array('d', 75, lock = True)      # [input]
        right_hand_pos_array = Array('d', 75, lock = True)     # [input]
        dual_hand_data_lock = Lock()
        dual_hand_state_array = Array('d', 14, lock = False)   # [output] current left, right hand state(14) data.
        dual_hand_action_array = Array('d', 14, lock = False)  # [output] current left, right hand action(14) data.
        hand_ctrl = Dex3_1_Controller(left_hand_pos_array, right_hand_pos_array, dual_hand_data_lock, dual_hand_state_array, dual_hand_action_array)
    elif args.ee == "dex1":
        left_gripper_value = Value('d', 0.0, lock=True)        # [input]
        right_gripper_value = Value('d', 0.0, lock=True)       # [input]
        dual_gripper_data_lock = Lock()
        dual_gripper_state_array = Array('d', 2, lock=False)   # current left, right gripper state(2) data.
        dual_gripper_action_array = Array('d', 2, lock=False)  # current left, right gripper action(2) data.
        gripper_ctrl = Dex1_1_Gripper_Controller(left_gripper_value, right_gripper_value, dual_gripper_data_lock, dual_gripper_state_array, dual_gripper_action_array)

    user_input = input("Please enter the start signal (enter 's' to start the subsequent program):\n")
    if user_input.lower() == 's':
        while True:
            head_img, head_img_fps = img_client.get_head_frame()
            tv_wrapper.set_display_image(head_img)
            tele_data = tv_wrapper.get_tele_data()
            if args.ee == "dex3" and args.xr_mode == "hand":
                with left_hand_pos_array.get_lock():
                    left_hand_pos_array[:] = tele_data.left_hand_pos.flatten()
                with right_hand_pos_array.get_lock():
                    right_hand_pos_array[:] = tele_data.right_hand_pos.flatten()
            elif args.ee == "dex1" and args.xr_mode == "controller":
                with left_gripper_value.get_lock():
                    left_gripper_value.value = tele_data.left_ctrl_triggerValue
                with right_gripper_value.get_lock():
                    right_gripper_value.value = tele_data.right_ctrl_triggerValue
            elif args.ee == "dex1" and args.xr_mode == "hand":
                with left_gripper_value.get_lock():
                    left_gripper_value.value = tele_data.left_hand_pinchValue
                with right_gripper_value.get_lock():
                    right_gripper_value.value = tele_data.right_hand_pinchValue
            else:
                pass

            # with dual_hand_data_lock:
            #     logger_mp.info(f"state : {list(dual_hand_state_array)} \naction: {list(dual_hand_action_array)} \n")
            time.sleep(0.01)

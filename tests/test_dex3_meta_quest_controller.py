import asyncio
from multiprocessing import Array, Lock, Value
from types import SimpleNamespace
import unittest
import threading
import time
from unittest.mock import AsyncMock, patch

import numpy as np
from televuer import TeleVuer

from teleop.robot_control.robot_hand_unitree import (
    DEX3_LEFT_Q_MAX,
    DEX3_LEFT_Q_MIN,
    DEX3_RIGHT_Q_MAX,
    DEX3_RIGHT_Q_MIN,
    Dex3_1_Left_JointIndex,
    Dex3_1_Right_JointIndex,
    Dex3_1_Controller_MetaQuest3,
)
from teleop.utils.controller_televuer import ControllerFreshnessTeleVuer


class Dex3MetaQuest3MappingTest(unittest.TestCase):
    def assertWithinBounds(self, value, lower, upper):
        self.assertTrue(np.all(value >= lower))
        self.assertTrue(np.all(value <= upper))

    def test_released_controls_keep_fingers_open(self):
        left, right = Dex3_1_Controller_MetaQuest3.controller_values_to_targets(
            10.0, 0.0, 10.0, 0.0
        )

        np.testing.assert_allclose(left, 0.0)
        np.testing.assert_allclose(right, 0.0)

    def test_trigger_controls_only_index_flexion(self):
        left, right = Dex3_1_Controller_MetaQuest3.controller_values_to_targets(
            0.0, 0.0, 0.0, 0.0
        )

        np.testing.assert_allclose(left[3:5], 0.0)
        np.testing.assert_allclose(right[3:5], 0.0)
        self.assertTrue(np.all(left[5:7] < 0.0))
        self.assertTrue(np.all(right[5:7] > 0.0))
        self.assertLess(left[0], 0.0)
        self.assertLess(right[0], 0.0)

    def test_squeeze_controls_only_middle_flexion(self):
        left, right = Dex3_1_Controller_MetaQuest3.controller_values_to_targets(
            10.0, 1.0, 10.0, 1.0
        )

        self.assertTrue(np.all(left[3:5] < 0.0))
        self.assertTrue(np.all(right[3:5] > 0.0))
        np.testing.assert_allclose(left[5:7], 0.0)
        np.testing.assert_allclose(right[5:7], 0.0)
        self.assertGreater(left[0], 0.0)
        self.assertGreater(right[0], 0.0)

    def test_inputs_are_clipped_and_outputs_stay_inside_urdf_limits(self):
        left, right = Dex3_1_Controller_MetaQuest3.controller_values_to_targets(
            -100.0, 100.0, float("nan"), float("inf")
        )

        self.assertTrue(np.all(np.isfinite(left)))
        self.assertTrue(np.all(np.isfinite(right)))
        self.assertWithinBounds(left, DEX3_LEFT_Q_MIN, DEX3_LEFT_Q_MAX)
        self.assertWithinBounds(right, DEX3_RIGHT_Q_MIN, DEX3_RIGHT_Q_MAX)

    def test_invalid_motor_state_falls_back_without_publishing_nan(self):
        state = np.array([float("nan"), float("inf"), 0.1, 0.2, 0.3, 0.4, 0.5])
        fallback = np.zeros(7)

        safe_state = Dex3_1_Controller_MetaQuest3._sanitize_joint_vector(
            state, DEX3_RIGHT_Q_MIN, DEX3_RIGHT_Q_MAX, fallback
        )

        self.assertTrue(np.all(np.isfinite(safe_state)))
        np.testing.assert_allclose(safe_state[:2], 0.0)
        self.assertWithinBounds(safe_state, DEX3_RIGHT_Q_MIN, DEX3_RIGHT_Q_MAX)

    def test_rate_limiter_bounds_every_joint_step(self):
        current = np.zeros(7)
        desired = np.ones(7)

        limited = Dex3_1_Controller_MetaQuest3._limit_target_step(
            current,
            desired,
            0.02,
            DEX3_RIGHT_Q_MIN,
            DEX3_RIGHT_Q_MAX,
        )

        self.assertTrue(np.all(np.abs(limited - current) <= 0.02))
        self.assertWithinBounds(limited, DEX3_RIGHT_Q_MIN, DEX3_RIGHT_Q_MAX)

    def test_rate_limiter_caps_target_around_measured_position(self):
        current = np.array([0.20, 0.20, -0.20, 0.20, 0.20, 0.20, 0.20])
        desired = np.array([1.0, 0.7, -1.0, 1.0, 1.0, 1.0, 1.0])
        measured = np.zeros(7)

        limited = Dex3_1_Controller_MetaQuest3._limit_target_step(
            current,
            desired,
            0.02,
            DEX3_RIGHT_Q_MIN,
            DEX3_RIGHT_Q_MAX,
            measured=measured,
            max_tracking_error=0.25,
        )

        self.assertTrue(np.all(limited <= measured + 0.25))
        self.assertTrue(np.all(limited >= measured - 0.25))
        self.assertTrue(np.all(np.abs(limited - current) <= 0.02))

    def test_unrecoverable_tracking_gap_stops_instead_of_commanding_a_jump(self):
        with self.assertRaisesRegex(RuntimeError, "tracking window"):
            Dex3_1_Controller_MetaQuest3._limit_target_step(
                np.zeros(7),
                np.zeros(7),
                0.02,
                DEX3_RIGHT_Q_MIN,
                DEX3_RIGHT_Q_MAX,
                measured=np.full(7, 1.5),
                max_tracking_error=0.25,
            )

    def test_controller_timestamp_must_be_recent(self):
        self.assertTrue(
            Dex3_1_Controller_MetaQuest3._timestamp_is_fresh(9.8, 10.0, 0.5)
        )
        self.assertFalse(
            Dex3_1_Controller_MetaQuest3._timestamp_is_fresh(9.0, 10.0, 0.5)
        )
        self.assertFalse(
            Dex3_1_Controller_MetaQuest3._timestamp_is_fresh(float("nan"), 10.0, 0.5)
        )

    def test_joint_enum_slots_match_canonical_dex3_dds_order(self):
        self.assertEqual(int(Dex3_1_Left_JointIndex.kLeftHandMiddle0), 3)
        self.assertEqual(int(Dex3_1_Left_JointIndex.kLeftHandMiddle1), 4)
        self.assertEqual(int(Dex3_1_Left_JointIndex.kLeftHandIndex0), 5)
        self.assertEqual(int(Dex3_1_Left_JointIndex.kLeftHandIndex1), 6)
        self.assertEqual(int(Dex3_1_Right_JointIndex.kRightHandMiddle0), 3)
        self.assertEqual(int(Dex3_1_Right_JointIndex.kRightHandMiddle1), 4)
        self.assertEqual(int(Dex3_1_Right_JointIndex.kRightHandIndex0), 5)
        self.assertEqual(int(Dex3_1_Right_JointIndex.kRightHandIndex1), 6)

    def test_timeout_command_disables_position_gains(self):
        message = Dex3_1_Controller_MetaQuest3._create_hand_cmd(
            Dex3_1_Left_JointIndex,
            timeout=True,
        )

        for motor_id in Dex3_1_Left_JointIndex:
            command = message.motor_cmd[motor_id]
            self.assertEqual(command.mode & 0x80, 0x80)
            self.assertEqual(command.kp, 0.0)
            self.assertEqual(command.kd, 0.0)

    def test_publisher_uses_canonical_motor_order_for_both_hands(self):
        class PublisherSpy:
            def __init__(self):
                self.messages = []

            def Write(self, message):
                self.messages.append(message)

        controller = Dex3_1_Controller_MetaQuest3.__new__(Dex3_1_Controller_MetaQuest3)
        controller._publish_lock = threading.Lock()
        controller.left_msg = controller._create_hand_cmd(Dex3_1_Left_JointIndex)
        controller.right_msg = controller._create_hand_cmd(Dex3_1_Right_JointIndex)
        controller.LeftHandCmb_publisher = PublisherSpy()
        controller.RightHandCmb_publisher = PublisherSpy()
        left_target = np.arange(7, dtype=float) * 0.1
        right_target = np.arange(7, dtype=float) * -0.1

        controller.ctrl_dual_hand(left_target, right_target)

        left_published = np.array([
            controller.left_msg.motor_cmd[motor_id].q
            for motor_id in Dex3_1_Left_JointIndex
        ])
        right_published = np.array([
            controller.right_msg.motor_cmd[motor_id].q
            for motor_id in Dex3_1_Right_JointIndex
        ])
        np.testing.assert_allclose(left_published, left_target)
        np.testing.assert_allclose(right_published, right_target)
        self.assertEqual(len(controller.LeftHandCmb_publisher.messages), 1)
        self.assertEqual(len(controller.RightHandCmb_publisher.messages), 1)

    def test_right_hand_publish_is_attempted_when_left_hand_fails(self):
        class PublisherSpy:
            def __init__(self, result):
                self.result = result
                self.calls = 0

            def Write(self, _message):
                self.calls += 1
                return self.result

        controller = Dex3_1_Controller_MetaQuest3.__new__(Dex3_1_Controller_MetaQuest3)
        controller._publish_lock = threading.Lock()
        controller.left_msg = controller._create_hand_cmd(Dex3_1_Left_JointIndex)
        controller.right_msg = controller._create_hand_cmd(Dex3_1_Right_JointIndex)
        controller.LeftHandCmb_publisher = PublisherSpy(False)
        controller.RightHandCmb_publisher = PublisherSpy(True)

        with self.assertRaisesRegex(RuntimeError, "left"):
            controller.ctrl_dual_hand(np.zeros(7), np.zeros(7))

        self.assertEqual(controller.LeftHandCmb_publisher.calls, 1)
        self.assertEqual(controller.RightHandCmb_publisher.calls, 1)

    def test_disable_retries_failed_hand_without_repeating_successful_hand(self):
        class SequencePublisher:
            def __init__(self, results):
                self.results = iter(results)
                self.calls = 0

            def Write(self, _message):
                self.calls += 1
                return next(self.results)

        controller = Dex3_1_Controller_MetaQuest3.__new__(Dex3_1_Controller_MetaQuest3)
        controller._publish_lock = threading.Lock()
        controller._error_lock = threading.Lock()
        controller._motors_disabled = threading.Event()
        controller._disable_error = None
        controller.LeftHandCmb_publisher = SequencePublisher([False, True])
        controller.RightHandCmb_publisher = SequencePublisher([True])

        controller._disable_hands(retries=2, retry_interval=0.0)

        self.assertEqual(controller.LeftHandCmb_publisher.calls, 2)
        self.assertEqual(controller.RightHandCmb_publisher.calls, 1)
        self.assertTrue(controller._motors_disabled.is_set())


class ControllerEventFreshnessTest(unittest.TestCase):
    @staticmethod
    def _event(trigger=0.0, squeeze=0.0):
        state = {"triggerValue": trigger, "squeezeValue": squeeze}
        return SimpleNamespace(value={
            "left": np.eye(4).reshape(-1).tolist(),
            "right": np.eye(4).reshape(-1).tolist(),
            "leftState": state.copy(),
            "rightState": state.copy(),
        })

    def test_controller_payload_validation_rejects_nonfinite_data(self):
        valid_event = self._event()
        invalid_event = self._event(trigger=float("nan"))
        wrong_pose_shape = self._event()
        wrong_pose_shape.value["left"] = np.eye(4)

        self.assertTrue(ControllerFreshnessTeleVuer._has_valid_controller_payload(valid_event))
        self.assertFalse(ControllerFreshnessTeleVuer._has_valid_controller_payload(invalid_event))
        self.assertFalse(ControllerFreshnessTeleVuer._has_valid_controller_payload(wrong_pose_shape))

    def test_valid_webxr_callback_updates_shared_timestamp(self):
        controller = ControllerFreshnessTeleVuer.__new__(ControllerFreshnessTeleVuer)
        controller.controller_event_timestamp_shared = Value('d', 0.0, lock=True)

        with patch.object(TeleVuer, "on_controller_move", new=AsyncMock()) as upstream:
            asyncio.run(controller.on_controller_move(self._event(), session=None))

        self.assertGreater(controller.controller_event_timestamp_shared.value, 0.0)
        upstream.assert_awaited_once()


class Dex3ControllerLifecycleTest(unittest.TestCase):
    def test_constructor_control_and_close_end_with_timeout_commands(self):
        class FakePublisher:
            instances = []

            def __init__(self, *_args):
                self.messages = []
                self.closed = False
                self.__class__.instances.append(self)

            def Init(self):
                pass

            def Write(self, message):
                self.messages.append(message)
                return True

            def Close(self):
                self.closed = True

        class FakeSubscriber:
            def __init__(self, *_args):
                self.closed = False
                self.message = SimpleNamespace(
                    motor_state=[SimpleNamespace(q=0.0) for _ in range(7)]
                )

            def Init(self):
                pass

            def Read(self):
                return self.message

            def Close(self):
                self.closed = True

        values = [
            Value('d', 10.0, lock=True),
            Value('d', 0.0, lock=True),
            Value('d', 10.0, lock=True),
            Value('d', 0.0, lock=True),
        ]
        input_lock = Lock()
        input_timestamp = Value('d', time.monotonic(), lock=True)
        xr_ready = Value('b', True, lock=True)
        output_lock = Lock()
        state_out = Array('d', 14, lock=False)
        action_out = Array('d', 14, lock=False)

        with patch("teleop.robot_control.robot_hand_unitree.ChannelPublisher", FakePublisher), \
             patch("teleop.robot_control.robot_hand_unitree.ChannelSubscriber", FakeSubscriber):
            controller = Dex3_1_Controller_MetaQuest3(
                *values,
                output_lock,
                state_out,
                action_out,
                fps=100.0,
                xr_motion_data_ready_in=xr_ready,
                controller_input_data_lock=input_lock,
                controller_input_timestamp_in=input_timestamp,
                dds_timeout=0.5,
            )
            time.sleep(0.03)
            controller.close()

        self.assertFalse(controller.hand_control_thread.is_alive())
        self.assertFalse(controller.subscribe_state_thread.is_alive())
        self.assertEqual(len(FakePublisher.instances), 2)
        for publisher in FakePublisher.instances:
            self.assertTrue(publisher.closed)
            self.assertGreater(len(publisher.messages), 0)
            final_message = publisher.messages[-1]
            for motor_id in range(7):
                self.assertEqual(final_message.motor_cmd[motor_id].mode & 0x80, 0x80)


if __name__ == "__main__":
    unittest.main()

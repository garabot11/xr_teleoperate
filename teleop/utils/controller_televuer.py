"""TeleVuer wrapper that exposes controller-event freshness.

The upstream TeleVuer ``motion_data_ready`` flag is intentionally latched after
the first XR event. That is useful for initialization, but it cannot detect an
XR event-stream stall. This module keeps the upstream submodule untouched and
adds a shared monotonic timestamp for controller mode. The bundled browser
client may repeat a stale sample when only a Touch controller disappears, so
that narrower loss condition cannot be detected reliably on the Python side.
"""

import time
from multiprocessing import Value

import numpy as np
from televuer import TeleVuer, TeleVuerWrapper


class ControllerFreshnessTeleVuer(TeleVuer):
    """TeleVuer variant that timestamps every valid controller event."""

    def __init__(self, *args, **kwargs):
        # This value must exist before TeleVuer forks its Vuer process.
        self.controller_event_timestamp_shared = Value('d', 0.0, lock=True)
        super().__init__(*args, **kwargs)

    @staticmethod
    def _has_valid_controller_payload(event):
        """Check the fields consumed by ``TeleVuer.on_controller_move``."""
        try:
            value = event.value
            left_pose = np.asarray(value["left"], dtype=float)
            right_pose = np.asarray(value["right"], dtype=float)
            left_state = value["leftState"]
            right_state = value["rightState"]
            if left_pose.shape != (16,) or right_pose.shape != (16,):
                return False
            if not np.all(np.isfinite(left_pose)) or not np.all(np.isfinite(right_pose)):
                return False
            if not isinstance(left_state, dict) or not isinstance(right_state, dict):
                return False
            for state in (left_state, right_state):
                trigger = float(state.get("triggerValue", 0.0))
                squeeze = float(state.get("squeezeValue", 0.0))
                if not np.isfinite(trigger) or not np.isfinite(squeeze):
                    return False
                for key in ("trigger", "squeeze", "thumbstick", "aButton", "bButton"):
                    bool(state.get(key, False))
                thumbstick = np.asarray(
                    state.get("thumbstickValue", [0.0, 0.0]),
                    dtype=float,
                )
                if thumbstick.shape != (2,) or not np.all(np.isfinite(thumbstick)):
                    return False
            return True
        except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
            return False

    async def on_controller_move(self, event, session, fps=60):
        """Process the controller event and refresh its shared timestamp."""
        payload_is_valid = self._has_valid_controller_payload(event)
        await super().on_controller_move(event, session, fps=fps)

        if payload_is_valid:
            with self.controller_event_timestamp_shared.get_lock():
                self.controller_event_timestamp_shared.value = time.monotonic()


class ControllerFreshnessTeleVuerWrapper(TeleVuerWrapper):
    """Drop-in TeleVuerWrapper for controller tracking with a heartbeat."""

    def __init__(self, use_hand_tracking, binocular=True, img_shape=(480, 1280),
                       display_fps=30.0, display_mode="immersive", zmq=False,
                       webrtc=False, webrtc_url=None, cert_file=None, key_file=None,
                       return_hand_rot_data=False, arm_reference_mode="head_yaw"):
        if use_hand_tracking:
            raise ValueError("ControllerFreshnessTeleVuerWrapper requires controller tracking.")
        if display_mode not in ("immersive", "pass-through", "ego"):
            raise ValueError(f"[TeleVuerWrapper] Unknown display_mode: {display_mode}")
        if arm_reference_mode not in ("head_position", "head_yaw"):
            raise ValueError(f"[TeleVuerWrapper] Unknown arm_reference_mode: {arm_reference_mode}")

        self.use_hand_tracking = False
        self.return_hand_rot_data = return_hand_rot_data
        self.arm_reference_mode = arm_reference_mode
        self.tvuer = ControllerFreshnessTeleVuer(
            use_hand_tracking=False,
            binocular=binocular,
            img_shape=img_shape,
            display_fps=display_fps,
            display_mode=display_mode,
            zmq=zmq,
            webrtc=webrtc,
            webrtc_url=webrtc_url,
            cert_file=cert_file,
            key_file=key_file,
        )

    @property
    def controller_event_timestamp_shared(self):
        """Shared monotonic timestamp updated by real WebXR controller events."""
        return self.tvuer.controller_event_timestamp_shared

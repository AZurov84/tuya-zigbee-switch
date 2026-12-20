from __future__ import annotations

from client import StubProc
from conftest import Device
from zcl_consts import (
    ZCL_ATTR_BASIC_RELAY_INTERLOCK,
    ZCL_CLUSTER_BASIC,
    ZCL_ATTR_ONOFF,
    ZCL_CLUSTER_ON_OFF,
    ZCL_CMD_ONOFF_OFF,
    ZCL_CMD_ONOFF_ON,
)


INTERLOCK_CONFIG = "Test;ThreeSpeed;SA0u;SB1u;SC2u;RA3;RB4;RC5;E3;M;"
RELAY_ENDPOINTS = (4, 5, 6)
RELAY_PINS = ("A3", "B4", "C5")


def make_interlocked_device():
    proc = StubProc(device_config=INTERLOCK_CONFIG).start()
    return proc, Device(proc)


def relay_states(device: Device) -> tuple[str, str, str]:
    return tuple(
        device.read_zigbee_attr(ep, ZCL_CLUSTER_ON_OFF, ZCL_ATTR_ONOFF)
        for ep in RELAY_ENDPOINTS
    )


def test_interlock_first_channel_turns_on_immediately():
    proc, device = make_interlocked_device()
    try:
        device.call_zigbee_cmd(RELAY_ENDPOINTS[0], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)
        assert relay_states(device) == ("1", "0", "0")
        assert device.get_gpio(RELAY_PINS[0])
    finally:
        proc.stop()


def test_interlock_switches_channels_after_500ms_break():
    proc, device = make_interlocked_device()
    try:
        device.call_zigbee_cmd(RELAY_ENDPOINTS[0], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)
        device.call_zigbee_cmd(RELAY_ENDPOINTS[1], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)

        assert relay_states(device) == ("0", "0", "0")
        assert not any(device.get_gpio(pin) for pin in RELAY_PINS)

        device.step_time(499)
        assert relay_states(device) == ("0", "0", "0")

        device.step_time(1)
        assert relay_states(device) == ("0", "1", "0")
        assert device.get_gpio(RELAY_PINS[1])
    finally:
        proc.stop()


def test_interlock_repeated_on_of_active_channel_turns_everything_off():
    proc, device = make_interlocked_device()
    try:
        device.call_zigbee_cmd(RELAY_ENDPOINTS[0], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)
        device.call_zigbee_cmd(RELAY_ENDPOINTS[0], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)
        assert relay_states(device) == ("0", "0", "0")
        assert not any(device.get_gpio(pin) for pin in RELAY_PINS)
    finally:
        proc.stop()


def test_interlock_off_for_inactive_channel_does_not_cancel_pending_target():
    proc, device = make_interlocked_device()
    try:
        device.call_zigbee_cmd(RELAY_ENDPOINTS[0], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)
        device.call_zigbee_cmd(RELAY_ENDPOINTS[1], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)
        device.call_zigbee_cmd(RELAY_ENDPOINTS[2], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_OFF)

        device.step_time(500)
        assert relay_states(device) == ("0", "1", "0")
    finally:
        proc.stop()


def test_interlock_off_for_pending_target_cancels_activation():
    proc, device = make_interlocked_device()
    try:
        device.call_zigbee_cmd(RELAY_ENDPOINTS[0], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)
        device.call_zigbee_cmd(RELAY_ENDPOINTS[1], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)
        device.call_zigbee_cmd(RELAY_ENDPOINTS[1], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_OFF)

        device.step_time(500)
        assert relay_states(device) == ("0", "0", "0")
    finally:
        proc.stop()


def test_interlock_new_request_replaces_previous_pending_target():
    proc, device = make_interlocked_device()
    try:
        device.call_zigbee_cmd(RELAY_ENDPOINTS[0], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)
        device.call_zigbee_cmd(RELAY_ENDPOINTS[1], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)
        device.call_zigbee_cmd(RELAY_ENDPOINTS[2], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)

        device.step_time(500)
        assert relay_states(device) == ("0", "0", "1")
    finally:
        proc.stop()


def test_interlock_applies_to_physical_switch_inputs():
    proc, device = make_interlocked_device()
    try:
        device.click_button("A0")
        assert relay_states(device) == ("1", "0", "0")

        device.click_button("B1")
        assert relay_states(device) == ("0", "0", "0")

        device.step_time(500)
        assert relay_states(device) == ("0", "1", "0")
    finally:
        proc.stop()


def test_devices_without_interlock_marker_keep_independent_relays():
    config = "Test;Independent;RA3;RB4;RC5;"
    proc = StubProc(device_config=config).start()
    device = Device(proc)
    try:
        for endpoint in (1, 2, 3):
            device.call_zigbee_cmd(endpoint, ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)
        assert tuple(device.read_zigbee_attr(ep, ZCL_CLUSTER_ON_OFF, ZCL_ATTR_ONOFF)
                     for ep in (1, 2, 3)) == ("1", "1", "1")
    finally:
        proc.stop()

def test_interlock_cancelled_transition_keeps_deadtime_for_next_request():
    proc, device = make_interlocked_device()
    try:
        device.call_zigbee_cmd(RELAY_ENDPOINTS[0], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)
        device.call_zigbee_cmd(RELAY_ENDPOINTS[1], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)
        device.step_time(200)
        device.call_zigbee_cmd(RELAY_ENDPOINTS[1], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_OFF)

        device.step_time(200)
        device.call_zigbee_cmd(RELAY_ENDPOINTS[2], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)
        assert relay_states(device) == ("0", "0", "0")

        device.step_time(499)
        assert relay_states(device) == ("0", "0", "0")
        device.step_time(1)
        assert relay_states(device) == ("0", "0", "1")
    finally:
        proc.stop()


def test_interlock_explicit_off_then_new_channel_observes_deadtime():
    proc, device = make_interlocked_device()
    try:
        device.call_zigbee_cmd(RELAY_ENDPOINTS[0], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)
        device.call_zigbee_cmd(RELAY_ENDPOINTS[0], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_OFF)
        device.call_zigbee_cmd(RELAY_ENDPOINTS[1], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)

        assert relay_states(device) == ("0", "0", "0")
        device.step_time(499)
        assert relay_states(device) == ("0", "0", "0")
        device.step_time(1)
        assert relay_states(device) == ("0", "1", "0")
    finally:
        proc.stop()


def test_interlock_repeated_on_for_pending_channel_cancels_activation():
    proc, device = make_interlocked_device()
    try:
        device.call_zigbee_cmd(RELAY_ENDPOINTS[0], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)
        device.call_zigbee_cmd(RELAY_ENDPOINTS[1], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)
        device.call_zigbee_cmd(RELAY_ENDPOINTS[1], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)

        assert relay_states(device) == ("0", "0", "0")
        device.step_time(500)
        assert relay_states(device) == ("0", "0", "0")
    finally:
        proc.stop()

# Trigger CI after enabling GitHub Actions for this fork.


def test_interlock_can_be_disabled_for_independent_relay_control():
    proc, device = make_interlocked_device()
    try:
        device.write_zigbee_attr(
            1, ZCL_CLUSTER_BASIC, ZCL_ATTR_BASIC_RELAY_INTERLOCK, "0"
        )
        for endpoint in RELAY_ENDPOINTS:
            device.call_zigbee_cmd(endpoint, ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)
        assert relay_states(device) == ("1", "1", "1")
    finally:
        proc.stop()


def test_enabling_interlock_turns_all_off_if_multiple_relays_are_active():
    proc, device = make_interlocked_device()
    try:
        device.write_zigbee_attr(
            1, ZCL_CLUSTER_BASIC, ZCL_ATTR_BASIC_RELAY_INTERLOCK, "0"
        )
        for endpoint in RELAY_ENDPOINTS:
            device.call_zigbee_cmd(endpoint, ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)
        assert relay_states(device) == ("1", "1", "1")

        device.write_zigbee_attr(
            1, ZCL_CLUSTER_BASIC, ZCL_ATTR_BASIC_RELAY_INTERLOCK, "1"
        )
        assert relay_states(device) == ("0", "0", "0")

        device.call_zigbee_cmd(RELAY_ENDPOINTS[0], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)
        device.call_zigbee_cmd(RELAY_ENDPOINTS[1], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)
        assert relay_states(device) == ("0", "0", "0")
        device.step_time(500)
        assert relay_states(device) == ("0", "1", "0")
    finally:
        proc.stop()


def test_disabling_interlock_cancels_pending_channel_activation():
    proc, device = make_interlocked_device()
    try:
        device.call_zigbee_cmd(RELAY_ENDPOINTS[0], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)
        device.call_zigbee_cmd(RELAY_ENDPOINTS[1], ZCL_CLUSTER_ON_OFF, ZCL_CMD_ONOFF_ON)
        device.write_zigbee_attr(
            1, ZCL_CLUSTER_BASIC, ZCL_ATTR_BASIC_RELAY_INTERLOCK, "0"
        )
        device.step_time(500)
        assert relay_states(device) == ("0", "0", "0")
    finally:
        proc.stop()

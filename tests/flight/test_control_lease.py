"""Exercise the ground lease worker and its caller with in-memory service futures."""
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import replace
from types import SimpleNamespace

import pytest

from ground_station_core.config import INTERFACE_VERSION
from ground_station_core.control_lease import ControlLease, LeaseEndpoints, LeaseProgress
from ground_station_core.event_log import EventLog
from ground_station_core.models import VehicleSnapshot


def _endpoints(requests, ready=True):
    """Capture every request with its independently completed service response."""
    def send(request):
        """Return a pending service response."""
        future = Future()
        requests.append((request, future))
        return future

    return LeaseEndpoints(
        node=SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: 1))),
        client=SimpleNamespace(service_is_ready=lambda: ready, call_async=send),
        acquire_type=SimpleNamespace(Request=SimpleNamespace),
    )


def test_late_release_cannot_confirm_another_term():
    """A timed-out release in the same ROS context cannot acknowledge a later grant."""
    lease, state, requests = ControlLease("test", EventLog()), LeaseProgress(), []
    snapshot = VehicleSnapshot(
        onboard_available=True, interface_version=INTERFACE_VERSION, control_authority=True,
        lease_generation=41, lease_grant_sequence=lease.next_sequence(),
    )
    endpoints = _endpoints(requests)
    lease.enable()
    with ThreadPoolExecutor(max_workers=1) as worker:
        first = worker.submit(lease.release, True, lambda: snapshot, .1)
        assert lease._release_requested.wait(.5)
        lease.update(endpoints, state, lambda: snapshot)
        assert not first.result(timeout=1.)
        # Accept another term with the same source before delivering the old release ACK.
        snapshot = VehicleSnapshot(onboard_available=True, interface_version=INTERFACE_VERSION)
        lease.enable()
        lease.update(endpoints, state, lambda: snapshot)
        assert [(r.sequence, r.release) for r, _ in requests] == [(2, True), (3, False)]
        requests[1][1].set_result(SimpleNamespace(granted=True, lease_generation=42))
        state.last_heartbeat = float("inf")  # This test has no heartbeat publisher.
        lease.update(endpoints, state, lambda: snapshot)
        assert state.granted_hint
        second = worker.submit(lease.release, True, lambda: snapshot, 1.)
        assert lease._release_requested.wait(.5)
        if not requests[0][1].cancelled():
            requests[0][1].set_result(SimpleNamespace(granted=True))
        lease.update(endpoints, state, lambda: snapshot)
        assert [(r.sequence, r.release) for r, _ in requests] == [(2, True), (3, False), (4, True)]
        assert [r.lease_generation for r, _ in requests] == [41, 0, 42]
        assert not second.done()
        requests[2][1].set_result(SimpleNamespace(granted=False, message="denied"))
        lease.update(endpoints, state, lambda: snapshot)
        assert not second.result(timeout=.5)


@pytest.mark.parametrize("outcome", ["granted", "refused", "error", "missing", "exit"])
def test_release_requires_ack(outcome):
    """A completed call or a stopped executor does not necessarily confirm a release."""
    lease, state, requests = ControlLease("test", EventLog()), LeaseProgress(), []
    snapshot = VehicleSnapshot(
        onboard_available=True, interface_version=INTERFACE_VERSION, control_authority=True,
        lease_generation=41, lease_grant_sequence=lease.next_sequence(),
    )
    endpoints = _endpoints(requests, ready=outcome != "missing")
    lease.enable()
    with ThreadPoolExecutor(max_workers=1) as worker:
        result = worker.submit(lease.release, True, lambda: snapshot, 2.)
        assert lease._release_requested.wait(1.)
        lease.update(endpoints, state, lambda: snapshot)
        if outcome == "missing":
            assert not requests
        else:
            assert len(requests) == 1 and requests[0][0].release
            future = requests[0][1]
            if outcome == "exit":
                lease.notify_context_exit()
            elif outcome == "error":
                future.set_exception(RuntimeError("service gone"))
            else:
                future.set_result(SimpleNamespace(granted=outcome == "granted", message=outcome))
            lease.update(endpoints, state, lambda: snapshot)
        assert result.result(timeout=.5) is (outcome == "granted")
    assert not lease.enabled
    if outcome in ("refused", "error", "missing"):
        assert lease.error


@pytest.mark.parametrize("acknowledged", [False, True])
def test_release_retry_after_service_outage_is_not_an_observer_exit(monkeypatch, acknowledged):
    """A second cleanup on the same connection must retry the first release, even without status."""
    now = 20.
    monkeypatch.setattr("ground_station_core.control_lease.time", SimpleNamespace(monotonic=lambda: now))
    lease, state, requests = ControlLease("test", EventLog()), LeaseProgress(), []
    idle = VehicleSnapshot(onboard_available=True, interface_version=INTERFACE_VERSION)
    endpoints = _endpoints(requests)
    assert lease.release(True, lambda: idle, timeout=0)  # Observation only.
    lease.enable()
    lease.update(endpoints, state, lambda: idle)
    if acknowledged:
        requests[0][1].set_result(SimpleNamespace(granted=True, lease_generation=41))
    assert not lease.release(True, lambda: idle, timeout=0)
    now += .7
    lease.update(_endpoints(requests, ready=False), state, lambda: idle)
    assert len(requests) == 1 and not lease._release_requested.is_set() and lease.error
    assert not lease.release(False, lambda: idle, timeout=0)
    with ThreadPoolExecutor(max_workers=1) as worker:
        retry = worker.submit(lease.release, True, lambda: idle, 1.)
        assert lease._release_requested.wait(.5)
        lease.update(endpoints, state, lambda: idle)
        request, reply = requests[-1]
        assert request.release and request.sequence == 2 and not retry.done()
        assert request.lease_generation == (41 if acknowledged else 0)
        assert request.cancel_acquire_sequence == (0 if acknowledged else 1)
        reply.set_result(SimpleNamespace(granted=True))
        lease.update(endpoints, state, lambda: idle)
        assert retry.result(timeout=.5)
    assert lease.release(True, lambda: idle, timeout=0) and len(requests) == 2


@pytest.mark.parametrize("outcome", ["missing", "error"])
def test_unanswered_acquire_cannot_hold_release_open(monkeypatch, outcome):
    """Fence an unconfirmed grant with an ordered release even if its reply never arrives."""
    now = 20.
    monkeypatch.setattr("ground_station_core.control_lease.time.monotonic", lambda: now)
    lease, state, requests = ControlLease("test", EventLog()), LeaseProgress(), []
    snapshot = VehicleSnapshot(onboard_available=True, interface_version=INTERFACE_VERSION)
    endpoints = _endpoints(requests)
    lease.enable()
    lease.update(endpoints, state, lambda: snapshot)
    assert len(requests) == 1 and not requests[0][0].release
    with ThreadPoolExecutor(max_workers=1) as worker:
        result = worker.submit(lease.release, True, lambda: snapshot, 1.)
        assert lease._release_requested.wait(.5)
        if outcome == "error":
            requests[0][1].set_exception(RuntimeError("uncertain grant"))
        now += .6
        lease.update(endpoints, state, lambda: snapshot)
        assert [(r.sequence, r.release) for r, _ in requests] == [(1, False), (2, True)]
        assert requests[1][0].cancel_acquire_sequence == requests[0][0].sequence
        assert requests[1][0].lease_generation == 0
        requests[1][1].set_result(SimpleNamespace(granted=True))
        lease.update(endpoints, state, lambda: snapshot)
        assert result.result(timeout=.5)
    if not requests[0][1].done():
        requests[0][1].set_result(SimpleNamespace(granted=True))
    lease.update(endpoints, state, lambda: snapshot)
    assert not lease.enabled and not state.granted_hint and len(requests) == 2


def test_lost_grant_reply_does_not_block_a_later_acquisition(monkeypatch):
    """An unanswered service call cannot permanently block acquisition after an outage."""
    now = 20.
    monkeypatch.setattr("time.monotonic", lambda: now)
    lease, state, requests = ControlLease("test", EventLog()), LeaseProgress(), []
    snapshot = VehicleSnapshot(onboard_available=True, interface_version=INTERFACE_VERSION)
    endpoints = _endpoints(requests)
    lease.enable()
    lease.update(endpoints, state, lambda: snapshot)
    now += requests[0][0].lease_duration_ms / 1000 + 1
    lease.update(endpoints, state, lambda: snapshot)
    assert [(r.sequence, r.lease_generation) for r, _ in requests] == [(1, 0), (2, 0)]
    assert requests[0][1].cancelled()
    requests[1][1].set_result(SimpleNamespace(granted=True, lease_generation=0))
    lease.update(endpoints, state, lambda: snapshot)
    assert not state.granted_hint and lease.error


def test_status_can_recover_a_lost_ack_but_expired_authority_requires_a_new_grant(monkeypatch):
    """Renew the observed term, adopt heartbeat recovery, then reacquire after a visible expiry."""
    now = 20.
    monkeypatch.setattr("time.monotonic", lambda: now)
    lease, state, requests = ControlLease("test", EventLog()), LeaseProgress(), []
    idle = VehicleSnapshot(onboard_available=True, interface_version=INTERFACE_VERSION)
    beats = []
    endpoints = replace(
        _endpoints(requests), heartbeat_type=lambda: SimpleNamespace(header=SimpleNamespace()),
        heartbeat_publisher=SimpleNamespace(publish=beats.append),
    )
    lease.enable()
    lease.update(endpoints, state, lambda: idle)
    for origin, generation in ((1, 41), (2, 42)):
        now += 1.
        active = replace(idle, control_authority=True, lease_active=True, lease_generation=generation,
                         lease_grant_sequence=origin)
        lease.update(endpoints, state, lambda: active)
    assert [beat.lease_generation for beat in beats] == [41, 42]
    assert len(requests) == 1 and requests[0][1].cancelled()
    now += 1.
    lease.update(endpoints, state, lambda: idle)
    assert len(beats) == 2
    assert [(r.sequence, r.lease_generation) for r, _ in requests] == [(1, 0), (4, 0)]


def test_late_cancellation_reply_does_not_clear_a_new_grant(monkeypatch):
    """Re-enable control before the reply to an unanswered application's cancellation arrives."""
    now = 20.
    monkeypatch.setattr("time.monotonic", lambda: now)
    lease, state, requests = ControlLease("test", EventLog()), LeaseProgress(), []
    idle = VehicleSnapshot(onboard_available=True, interface_version=INTERFACE_VERSION)
    endpoints = _endpoints(requests)
    lease.enable()
    lease.update(endpoints, state, lambda: idle)
    assert not lease.release(True, lambda: idle, timeout=0)
    now += .6
    lease.update(endpoints, state, lambda: idle)
    cancellation, reply = requests[-1]
    assert cancellation.release and cancellation.cancel_acquire_sequence == 1
    assert reply.set_running_or_notify_cancel()
    lease.enable()
    now += 1.
    lease.update(endpoints, state, lambda: idle)
    assert requests[-1][0].sequence == 3 and not requests[-1][0].release
    assert not requests[-1][0].cancel_acquire_sequence
    requests[-1][1].set_result(SimpleNamespace(granted=True, lease_generation=42))
    state.last_heartbeat = float("inf")
    lease.update(endpoints, state, lambda: idle)
    reply.set_result(SimpleNamespace(granted=True))
    lease.update(endpoints, state, lambda: idle)
    assert state.grant_generation == 42 and lease.enabled and len(requests) == 3


@pytest.mark.parametrize("retry", ["unanswered", "rejected", "error"])
def test_exit_withdraws_the_first_unanswered_application_and_its_retry(monkeypatch, retry):
    """A rejected retry does not prove the first request failed. Wait for the withdrawal ACK."""
    now = 20.
    monkeypatch.setattr("time.monotonic", lambda: now)
    lease, state, requests = ControlLease("test", EventLog()), LeaseProgress(), []
    endpoints = _endpoints(requests)
    idle = VehicleSnapshot(onboard_available=True, interface_version=INTERFACE_VERSION)
    lease.enable()
    lease.update(endpoints, state, lambda: idle)
    now += 1.6
    lease.update(endpoints, state, lambda: idle)
    assert requests[0][1].cancelled()
    if retry == "rejected":
        requests[1][1].set_result(SimpleNamespace(granted=False, message="续租须提供当前持权代次"))
    elif retry == "error":
        requests[1][1].set_exception(RuntimeError("unknown"))
    lease.update(endpoints, state, lambda: idle)
    with ThreadPoolExecutor(max_workers=1) as worker:
        release = worker.submit(lease.release, True, lambda: idle, 1.)
        assert lease._release_requested.wait(.5)
        now += .6
        lease.update(endpoints, state, lambda: idle)
        assert [(r.sequence, r.release, r.cancel_acquire_sequence) for r, _ in requests] == [
            (1, False, 0), (2, False, 1), (3, True, 1),
        ]
        assert not release.done()
        requests[2][1].set_result(SimpleNamespace(granted=True))
        lease.update(endpoints, state, lambda: idle)
        assert release.result(timeout=.5)


def test_long_outage_needs_only_one_withdrawal_and_one_pending_future(monkeypatch):
    """Every retry of the unresolved intent can be cancelled without growing an exit queue."""
    now = 20.
    monkeypatch.setattr("time.monotonic", lambda: now)
    lease, state, requests = ControlLease("test", EventLog()), LeaseProgress(), []
    endpoints = _endpoints(requests)
    idle = VehicleSnapshot(onboard_available=True, interface_version=INTERFACE_VERSION)
    lease.enable()
    for _ in range(256):
        lease.update(endpoints, state, lambda: idle)
        now += 1.6
    assert len(requests) == 256
    assert all(reply.cancelled() for _, reply in requests[:-1])
    assert not lease.release(True, lambda: idle, timeout=0)
    lease.update(endpoints, state, lambda: idle)
    assert len(requests) == 257 and requests[-1][0].release
    assert {r.cancel_acquire_sequence for r, _ in requests[1:]} == {1}


def test_status_recovery_detaches_the_retry_before_reacquisition(monkeypatch):
    """A late reply cannot revive a grant superseded by status or attach the next application to it."""
    now = 20.
    monkeypatch.setattr("time.monotonic", lambda: now)
    lease, state, requests, beats = ControlLease("test", EventLog()), LeaseProgress(), [], []
    endpoints = replace(
        _endpoints(requests), heartbeat_type=lambda: SimpleNamespace(header=SimpleNamespace()),
        heartbeat_publisher=SimpleNamespace(publish=beats.append),
    )
    idle = VehicleSnapshot(onboard_available=True, interface_version=INTERFACE_VERSION)
    lease.enable()
    lease.update(endpoints, state, lambda: idle)
    now += 1.6
    lease.update(endpoints, state, lambda: idle)
    delayed_reply = requests[-1][1]
    assert delayed_reply.set_running_or_notify_cancel()
    for origin, generation in ((2, 41), (3, 42)):
        now += .3
        active = replace(idle, control_authority=True, lease_active=True, lease_generation=generation,
                         lease_grant_sequence=origin)
        lease.update(endpoints, state, lambda: active)
    delayed_reply.set_result(SimpleNamespace(granted=True, lease_generation=41))
    now += .5
    lease.update(endpoints, state, lambda: idle)
    assert [beat.lease_generation for beat in beats] == [41, 42]
    assert requests[-1][0].sequence == 5 and not requests[-1][0].cancel_acquire_sequence
    requests[-1][1].set_result(SimpleNamespace(granted=True, lease_generation=43))
    assert not lease.release(True, lambda: idle, timeout=0)
    lease.update(endpoints, state, lambda: idle)
    release = requests[-1][0]
    assert release.release and release.lease_generation == 43 and not release.cancel_acquire_sequence


@pytest.mark.parametrize("outcome", [
    "refused", "lost", "old_status", "earlier_recovery", "granted", "granted_old_status",
])
def test_release_after_grant_hint_expires_before_the_idle_snapshot(monkeypatch, outcome):
    """The 1 s grant hint expires before a pre-grant status ages out at 2.5 s."""
    now = 20.
    monkeypatch.setattr("ground_station_core.control_lease.time", SimpleNamespace(monotonic=lambda: now))
    lease, state, requests, beats = ControlLease("test", EventLog()), LeaseProgress(), [], []
    endpoints = replace(
        _endpoints(requests), heartbeat_type=lambda: SimpleNamespace(header=SimpleNamespace()),
        heartbeat_publisher=SimpleNamespace(publish=beats.append),
    )
    idle = VehicleSnapshot(onboard_available=True, interface_version=INTERFACE_VERSION)
    lease.enable()
    lease.update(endpoints, state, lambda: idle)
    requests[0][1].set_result(SimpleNamespace(granted=True, lease_generation=41))
    lease.update(endpoints, state, lambda: idle)
    assert [beat.lease_generation for beat in beats] == [41]
    now += 1.2
    idle = replace(idle, status_age_seconds=1.2)
    lease.update(endpoints, state, lambda: idle)
    assert [r.sequence for r, _ in requests] == [1, 3]
    assert not requests[-1][0].lease_generation and not requests[-1][0].cancel_acquire_sequence
    if outcome == "refused":
        requests[-1][1].set_result(SimpleNamespace(granted=False, message="续租须提供当前持权代次"))
    elif outcome.startswith("granted"):
        requests[-1][1].set_result(SimpleNamespace(granted=True, lease_generation=42))
    if outcome.endswith("old_status"):
        # An old active status proves nothing about the replacement.
        idle = replace(idle, control_authority=True, lease_active=True,
                       lease_generation=41, lease_grant_sequence=1)
    elif outcome == "earlier_recovery":
        # Heartbeat 2 recovered a new term, but cannot account for pending application 3.
        idle = replace(idle, control_authority=True, lease_active=True,
                       lease_generation=42, lease_grant_sequence=2)
    with ThreadPoolExecutor(max_workers=1) as worker:
        result = worker.submit(lease.release, True, lambda: idle, 1.)
        assert lease._release_requested.wait(.5)
        if outcome == "lost":
            now += .6
        lease.update(endpoints, state, lambda: idle)
        request, reply = requests[-1]
        assert request.release and not result.done()
        recovered = outcome == "earlier_recovery"
        assert request.lease_generation == (42 if recovered or outcome.startswith("granted") else 41)
        assert request.cancel_acquire_sequence == (3 if recovered or outcome in ("lost", "old_status") else 0)
        reply.set_result(SimpleNamespace(granted=True))
        lease.update(endpoints, state, lambda: idle)
        assert result.result(timeout=.5)


@pytest.mark.parametrize("acknowledged", [False, True])
def test_previous_status_cannot_override_the_next_grant_on_reenable(acknowledged):
    """One ROS connection can outlive an acknowledged or timed-out release."""
    lease, state, requests = ControlLease("test", EventLog()), LeaseProgress(), []
    state.last_heartbeat = float("inf")  # No heartbeat publisher for this service-only exchange.
    endpoints = _endpoints(requests)
    idle = VehicleSnapshot(onboard_available=True, interface_version=INTERFACE_VERSION)
    old = replace(idle, control_authority=True, lease_active=True, lease_generation=41,
                  lease_grant_sequence=lease.next_sequence())
    lease.enable()
    assert not lease.release(True, lambda: old, timeout=0)
    lease.update(endpoints, state, lambda: old)
    if acknowledged:
        requests[0][1].set_result(SimpleNamespace(granted=True))
        lease.update(endpoints, state, lambda: old)
    lease.enable()
    lease.update(endpoints, state, lambda: idle)
    requests[1][1].set_result(SimpleNamespace(granted=True, lease_generation=42))
    lease.update(endpoints, state, lambda: idle)
    assert not lease.release(True, lambda: old, timeout=0)
    lease.update(endpoints, state, lambda: old)
    assert [r.lease_generation for r, _ in requests] == [41, 0, 42]


@pytest.mark.parametrize("withdrawal_ack", [False, True])
@pytest.mark.parametrize("new_ack", [False, True])
def test_unknown_old_grant_cannot_displace_a_new_grant(monkeypatch, withdrawal_ack, new_ack):
    """Neither status nor an acquisition ACK revealed the generation of the withdrawn grant."""
    now = 20.
    monkeypatch.setattr("ground_station_core.control_lease.time", SimpleNamespace(monotonic=lambda: now))
    lease, state, requests, beats = ControlLease("test", EventLog()), LeaseProgress(), [], []
    endpoints = replace(
        _endpoints(requests), heartbeat_type=lambda: SimpleNamespace(header=SimpleNamespace()),
        heartbeat_publisher=SimpleNamespace(publish=beats.append),
    )
    idle = VehicleSnapshot(onboard_available=True, interface_version=INTERFACE_VERSION)
    lease.enable()
    lease.update(endpoints, state, lambda: idle)
    assert not lease.release(True, lambda: idle, timeout=0)
    now += .8
    lease.update(endpoints, state, lambda: idle)
    assert requests[1][0].release and requests[1][0].cancel_acquire_sequence == 1
    if withdrawal_ack:
        requests[1][1].set_result(SimpleNamespace(granted=True, lease_generation=0))
        lease.update(endpoints, state, lambda: idle)
    now += .3
    lease.enable()
    lease.update(endpoints, state, lambda: idle)
    assert requests[2][0].sequence == 3 and not requests[2][0].cancel_acquire_sequence
    if new_ack:
        requests[2][1].set_result(SimpleNamespace(granted=True, lease_generation=42))
        lease.update(endpoints, state, lambda: idle)

    for origin, generation in ((1, 41), (3, 42), (3, 42)):
        now += .25
        status = replace(idle, control_authority=True, lease_active=True, lease_generation=generation,
                         lease_grant_sequence=origin)
        lease.update(endpoints, state, lambda: status)
    assert [(beat.sequence, beat.lease_generation) for beat in beats] == [
        (sequence, 42) for sequence in range(4, 8 if new_ack else 6)
    ]
    assert not lease.release(True, lambda: status, timeout=0)
    lease.update(endpoints, state, lambda: status)
    release = requests[-1][0]
    assert release.release and release.sequence == (8 if new_ack else 6)
    assert release.lease_generation == 42 and not release.cancel_acquire_sequence


@pytest.mark.parametrize("still_owned", [False, True])
def test_denied_reenable_cannot_acknowledge_an_old_withdrawal(monkeypatch, still_owned):
    """Do not forget withdrawal 2 when a newer request 3 was refused by the same owner."""
    now = 20.
    monkeypatch.setattr("ground_station_core.control_lease.time", SimpleNamespace(monotonic=lambda: now))
    lease, state, requests = ControlLease("test", EventLog()), LeaseProgress(), []
    endpoints = _endpoints(requests)
    idle = VehicleSnapshot(onboard_available=True, interface_version=INTERFACE_VERSION)
    lease.enable()
    lease.update(endpoints, state, lambda: idle)
    now += .1
    assert not lease.release(True, lambda: idle, timeout=0)
    now += .4
    lease.update(endpoints, state, lambda: idle)
    now += .6
    lease.enable()
    lease.update(endpoints, state, lambda: idle)
    requests[2][1].set_result(SimpleNamespace(granted=False, message="续租须提供当前持权代次"))
    now += .1
    lease.update(endpoints, state, lambda: idle)
    with ThreadPoolExecutor(max_workers=1) as worker:
        result = worker.submit(lease.release, True, lambda: idle, 1.)
        assert lease._release_requested.wait(.5)
        lease.update(endpoints, state, lambda: idle)
        assert [(r.sequence, r.release, r.cancel_acquire_sequence) for r, _ in requests] == [
            (1, False, 0), (2, True, 1), (3, False, 0), (4, True, 1),
        ]
        assert not result.done()
        requests[3][1].set_result(SimpleNamespace(granted=still_owned, message="未释放现有控制权"))
        lease.update(endpoints, state, lambda: idle)
        assert result.result(timeout=.5) is still_owned


def test_sent_withdrawal_fences_cached_and_delayed_status_before_its_reply(monkeypatch):
    """A still-owning server cannot make a released term eligible for heartbeats or commands."""
    from guided_interfaces.msg import ControlStatus
    from ground_station_core.ros_controller import GroundStationRosController

    now = 20.
    monkeypatch.setattr("ground_station_core.control_lease.time", SimpleNamespace(monotonic=lambda: now))
    client = GroundStationRosController(source_id="test")
    lease, state, requests, beats = client._lease, LeaseProgress(), [], []
    endpoints = replace(
        _endpoints(requests), heartbeat_type=lambda: SimpleNamespace(header=SimpleNamespace()),
        heartbeat_publisher=SimpleNamespace(publish=beats.append),
    )
    lease.enable()
    status = ControlStatus(
        interface_version=INTERFACE_VERSION, lease_owner="test", lease_active=True,
        lease_client_instance=lease.client_instance, lease_generation=830,
        lease_grant_sequence=lease.next_sequence(),
    )
    client._state.update(status)
    assert client.snapshot().control_authority and client.lease_generation == 830
    assert not lease.release(True, client.snapshot, timeout=0)
    lease.update(endpoints, state, client.snapshot)
    assert requests[0][0].sequence == 2 and requests[0][0].release
    assert not client.snapshot().control_authority and client.lease_generation == 0
    lease.enable()
    client._state.update(status)
    lease.update(endpoints, state, client.snapshot)
    assert not client.snapshot().control_authority and client.lease_generation == 0
    assert requests[-1][0].sequence == 3 and not requests[-1][0].release
    status.lease_generation = 53  # A later generation may have a smaller boot seed.
    status.lease_grant_sequence = 2
    client._state.update(status)
    assert not client.snapshot().control_authority and client.lease_generation == 0
    status.lease_grant_sequence = 3
    client._state.update(status)
    assert client.snapshot().control_authority and client.lease_generation == 53
    lease.update(endpoints, state, client.snapshot)
    now += 1.2
    status.lease_generation, status.lease_grant_sequence = 830, 1
    client._state.update(status)
    assert not client.snapshot().control_authority and client.lease_generation == 0
    lease.update(endpoints, state, client.snapshot)
    assert [(beat.sequence, beat.lease_generation) for beat in beats] == [(4, 53), (5, 53)]
    assert len(requests) == 2

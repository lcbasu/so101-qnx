import errno
import os

import pytest
from fakes import RecordingOps, make_tree

from so101_bridge.contract import ContractError, Limits
from so101_bridge.store import (
    DriverGone,
    FsJointStore,
    StoreError,
    WriteRefused,
    store_error,
)


def test_reads_every_file_of_the_contract(tmp_path):
    store = FsJointStore(str(make_tree(tmp_path)))
    reading = store.read_joint("elbow_flex")
    assert reading.position == 2214
    assert reading.goal == 2214
    assert reading.load == 12
    assert reading.temp == 38
    assert reading.torque is True
    assert reading.limits == Limits(1024, 3010, 1800, 40)
    assert store.read_status().pid == 319510
    assert store.read_timing().window_cycles == 5000
    assert store.read_events()[0].kind == "client"
    assert store.read_clients()[0].name == "scsbus-bridge"


def test_reads_are_fresh_snapshots_through_a_held_descriptor(tmp_path):
    ops = RecordingOps()
    store = FsJointStore(str(make_tree(tmp_path)), ops)
    assert store.read_position("elbow_flex") == 2214
    (tmp_path / "elbow_flex" / "position").write_text("2230\n")
    assert store.read_position("elbow_flex") == 2230
    assert len(ops.opened) == 1


def test_missing_root_is_driver_gone(tmp_path):
    store = FsJointStore(str(tmp_path / "so101"))
    with pytest.raises(DriverGone) as caught:
        store.read_status()
    assert caught.value.path.endswith("/so101/status")
    assert caught.value.reason == os.strerror(errno.ENOENT)


def test_stale_descriptor_is_driver_gone_and_drops_every_fd(tmp_path):
    ops = RecordingOps()
    store = FsJointStore(str(make_tree(tmp_path)), ops)
    store.read_status()
    store.read_position("gripper")
    ops.pread = _raise(errno.EBADF)
    with pytest.raises(DriverGone):
        store.read_status()
    assert ops.opened == {}


def test_malformed_text_is_a_contract_error_naming_the_file(tmp_path):
    make_tree(tmp_path)
    (tmp_path / "wrist_flex" / "load").write_text("lots\n")
    with pytest.raises(ContractError, match="wrist_flex/load"):
        FsJointStore(str(tmp_path)).read_joint("wrist_flex")


def test_write_id_refused_by_secpol_keeps_the_os_words(tmp_path):
    ops = RecordingOps()
    ops.fail_open["/elbow_flex/id"] = errno.EACCES
    store = FsJointStore(str(make_tree(tmp_path)), ops)
    with pytest.raises(WriteRefused) as caught:
        store.write_id("elbow_flex", 7)
    assert str(caught.value) == f"{tmp_path}/elbow_flex/id: Permission denied"


def test_write_id_refused_at_write_time_closes_the_fd(tmp_path):
    ops = RecordingOps()
    ops.fail_write["/elbow_flex/id"] = errno.EACCES
    store = FsJointStore(str(make_tree(tmp_path)), ops)
    with pytest.raises(WriteRefused):
        store.write_id("elbow_flex", 7)
    assert ops.closed == [f"{tmp_path}/elbow_flex/id"]


def test_write_id_allowed_writes_one_line(tmp_path):
    store = FsJointStore(str(make_tree(tmp_path)))
    store.write_id("elbow_flex", 7)
    assert (tmp_path / "elbow_flex" / "id").read_text() == "7\n"


def test_goal_writer_holds_every_goal_open_until_closed(tmp_path):
    ops = RecordingOps()
    store = FsJointStore(str(make_tree(tmp_path)), ops)
    writer = store.open_goals()
    assert len(ops.open_for_writing()) == 6
    writer.write("elbow_flex", 2400)
    assert ops.writes == [(f"{tmp_path}/elbow_flex/goal", b"2400\n")]
    writer.close()
    assert ops.open_for_writing() == []
    writer.close()  # closing twice is harmless


def test_goal_writer_open_failure_closes_what_it_opened(tmp_path):
    ops = RecordingOps()
    ops.fail_open["/wrist_flex/goal"] = errno.ENOENT
    store = FsJointStore(str(make_tree(tmp_path)), ops)
    with pytest.raises(DriverGone):
        store.open_goals()
    assert ops.open_for_writing() == []
    assert len(ops.closed) == 3


def test_goal_write_after_driver_exit_is_driver_gone(tmp_path):
    ops = RecordingOps()
    store = FsJointStore(str(make_tree(tmp_path)), ops)
    writer = store.open_goals()
    ops.fail_write["/goal"] = errno.EBADF
    with pytest.raises(DriverGone):
        writer.write("gripper", 1920)


def test_goal_write_to_a_closed_writer_is_a_clear_error(tmp_path):
    writer = FsJointStore(str(make_tree(tmp_path))).open_goals()
    writer.close()
    with pytest.raises(StoreError, match="not open"):
        writer.write("gripper", 1920)


@pytest.mark.parametrize(
    "code,kind",
    [
        (errno.ENOENT, DriverGone),
        (errno.ENXIO, DriverGone),
        (errno.EBADF, DriverGone),
        (errno.EACCES, WriteRefused),
        (errno.EPERM, WriteRefused),
        (errno.EINVAL, StoreError),
    ],
)
def test_store_error_classifies_errno(code, kind):
    error = store_error("/dev/so101/x", OSError(code, "ignored"))
    assert type(error) is kind
    assert error.reason == os.strerror(code)


def _raise(code):
    def fail(*_args):
        raise OSError(code, os.strerror(code))

    return fail

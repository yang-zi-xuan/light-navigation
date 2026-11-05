# Marker 状态校验：增删、寿命、对象及点数预算与显式恢复。
from visualization_msgs.msg import Marker
from g1_console.markers import MarkerStore


# 构造指定 ns/id、增删操作和秒级寿命的最小 Marker 测试样本。
def marker(identity, action=Marker.ADD, lifetime=0):
    result = Marker(ns="test", id=identity, action=action)
    result.lifetime.sec = lifetime
    return result


# 按 ID 删除其中一个对象，再用无 frame 的 DELETEALL 清空全部对象。
def test_incremental_add_delete_and_deleteall_preserve_other_ids():
    store = MarkerStore(3)
    store.apply(marker(1), 0)
    store.apply(marker(2), 0)
    store.apply(marker(1, Marker.DELETE), 1)
    assert list(store.entries) == [("test", 2)]
    delete_all = marker(0, Marker.DELETEALL)
    assert delete_all.header.frame_id == ""
    store.apply(delete_all, 1)
    assert not store.entries


# 检查寿命从接收时刻起算，以及对象超限错误只能经 DELETEALL 解除。
def test_lifetime_uses_receipt_deadline_and_budget_error_is_explicit():
    store = MarkerStore(1)
    store.apply(marker(1, lifetime=2), 10)
    assert not store.expire(11)
    assert store.entries[("test", 1)].expires_at == 12
    store.apply(marker(2), 11)
    assert "budget" in store.error
    store.apply(marker(0, Marker.DELETEALL), 11)
    assert store.error is None
    store.apply(marker(3, lifetime=1), 11)
    assert store.expire(12) and not store.entries


# 锁存队列溢出后普通 ADD 不恢复缓存；显式清空后重新接受 ADD。
def test_queue_overflow_recovery_requires_explicit_clear():
    store = MarkerStore(2)
    store.overflow()
    store.apply(marker(1), 0)
    assert not store.entries and store.error
    store.apply(marker(0, Marker.DELETEALL), 0)
    store.apply(marker(1), 0)
    assert len(store.entries) == 1 and store.error is None


# 重复替换同一对象不累计多余点数，新对象超过全层点预算时必须报告错误。
def test_total_marker_point_budget_and_replacement_accounting():
    from geometry_msgs.msg import Point

    store = MarkerStore(3, max_points=1)
    first = marker(1)
    first.points = [Point()]
    store.apply(first, 0)
    store.apply(first, 0)
    assert store.point_count == 1
    second = marker(2)
    second.points = [Point()]
    store.apply(second, 0)
    assert "geometry" in store.error
    store.apply(marker(0, Marker.DELETEALL), 0)
    assert store.point_count == 0

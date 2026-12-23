"""자리 기억 (12/13 설계 결정 13·14번)."""
from tb3_core.spots import UNCERTAIN_DISMISS, SpotMemory


def test_repeated_uncertain_dismiss_escalates_on_third():
    m = SpotMemory(radius=0.6, repeat_n=3, repeat_window_sec=600)
    assert m.note_dismiss((1.0, 0.0), 0.0) == 1
    assert m.note_dismiss((1.2, 0.1), 100.0) == 2           # 같은 자리(0.6m 안)
    assert m.note_dismiss((3.0, 0.0), 150.0) == 1           # 다른 자리
    n = m.note_dismiss((0.9, -0.1), 200.0)
    assert n == 3 and m.repeated(n)
    m.forget_dismisses((1.0, 0.0))
    assert m.note_dismiss((1.0, 0.0), 210.0) == 1


def test_dismiss_window_expires():
    m = SpotMemory(repeat_n=3, repeat_window_sec=600)
    m.note_dismiss((1.0, 0.0), 0.0)
    m.note_dismiss((1.0, 0.0), 100.0)
    assert m.note_dismiss((1.0, 0.0), 700.0) == 2            # 첫 번째는 10분 지나 빠짐
    assert m.note_dismiss(None, 710.0) == 0


def test_uncertain_reasons_exclude_confident_ok():
    assert 'person_lost' in UNCERTAIN_DISMISS
    for ok in ('standing', 'posture_recovered', 'lying_allowed_zone'):
        assert ok not in UNCERTAIN_DISMISS


def test_ignored_spot_expires():
    m = SpotMemory(radius=0.6)
    m.ignore((1.0, 0.0), 60.0, 0.0)
    assert m.is_ignored((1.3, 0.0), 30.0)
    assert not m.is_ignored((2.0, 0.0), 30.0)
    assert not m.is_ignored((1.0, 0.0), 61.0)


def test_lying_still_there_stays_ignored_but_refall_rearms():
    """관제가 닫은 자리: 그대로 누운 마네킹은 계속 무시, 그 자리에서 앉거나 선 뒤 다시 누우면 새 낙상"""
    m = SpotMemory(radius=0.6)
    m.ignore((1.0, 0.0), 1800.0, 0.0, kind='ended')
    assert m.is_ignored((1.0, 0.0), 10.0, lying_sure=True)   # 아직 무장 안 됨
    m.saw_upright((1.1, 0.0), 20.0)                          # 일어나 앉음
    assert m.is_ignored((1.0, 0.0), 25.0, lying_sure=False)  # 앉아 있는 동안은 여전히 무시
    assert not m.is_ignored((1.0, 0.0), 30.0, lying_sure=True)   # 다시 누움 → 새 낙상
    assert not m.is_ignored((1.0, 0.0), 31.0)                # 그 무시 항목은 지워짐

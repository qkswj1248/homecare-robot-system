from scene import hidden


def test_shelf_blocks_first_view_but_not_side_view():
    assert hidden(dict(x=-.4, y=-.2, yaw=1.57))
    assert not hidden(dict(x=.21, y=-.21, yaw=2.36))
    assert not hidden(dict(x=.37, y=0., yaw=2.62))


def test_shelf_behind_robot_does_not_count():
    assert not hidden(dict(x=-.6, y=.8, yaw=-1.57))



def test_recorded_demo_requires_escalation(tmp_path):
    import json
    from pathlib import Path
    from unittest.mock import Mock
    from scene import Evidence
    record = Path(__file__).resolve().parents[3] / 'step/data/tray_check/occluded/20261215-205247/events.json'
    history = json.loads(record.read_text(encoding='utf8'))
    evidence = Evidence.__new__(Evidence)
    evidence.node, evidence.sub, evidence.folder, evidence.caption = Mock(), Mock(), tmp_path, Mock()
    assert evidence.finish(history)
    assert not evidence.finish([e for e in history if e['type'] != 'assessment_updated'])

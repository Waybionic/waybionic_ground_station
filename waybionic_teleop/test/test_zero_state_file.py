"""A damaged zero file costs the saved zero, never the arm drives node."""

from types import SimpleNamespace

import pytest

from waybionic_teleop.sim_arm_drives_node import SimArmDrives


@pytest.mark.parametrize('offset', ['.inf', '-.inf', '.nan', 'text'])
def test_an_offset_that_is_no_whole_number_is_ignored_with_a_warning(tmp_path, offset):
    path = tmp_path / 'drive_zero.yaml'
    path.write_text(f'drives:\n  base_yaw: {{can_id: 1, offset: {offset}}}\n', encoding='utf-8')
    warnings = []
    node = SimpleNamespace(
        zero_state=path, map=SimpleNamespace(
            drives=[SimpleNamespace(name='base_yaw', can_id=1)]),
        get_logger=lambda: SimpleNamespace(warning=warnings.append))
    assert SimArmDrives.load_zero(node) == {}
    assert len(warnings) == 1 and 'Ignoring the zero saved in' in warnings[0]

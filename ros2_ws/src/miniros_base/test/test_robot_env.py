import pytest

from miniros_base.robot_env import bridge_overrides


def test_no_override_keeps_base_yaml():
    assert bridge_overrides({}) == {}


def test_ticks_per_rev_from_env():
    assert bridge_overrides({'MINIROS_TICKS_PER_REV': '1320'}) == {'ticks_per_rev': 1320}


def test_blank_value_is_ignored():
    assert bridge_overrides({'MINIROS_TICKS_PER_REV': '  '}) == {}


@pytest.mark.parametrize('bad', ['abc', '0', '-5', '12.5', '100000'])
def test_bad_value_is_rejected(bad):
    with pytest.raises(ValueError, match='MINIROS_TICKS_PER_REV'):
        bridge_overrides({'MINIROS_TICKS_PER_REV': bad})

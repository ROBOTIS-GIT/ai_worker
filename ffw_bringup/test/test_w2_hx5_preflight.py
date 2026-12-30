from unittest.mock import patch

import pytest

from ffw_bringup import w2_hx5_preflight as guard


def test_all_ids_required_every_round():
    ids = []

    def ping(device):
        ids.append(device)
        return guard.MODELS[device], 0, 0

    with patch.object(guard.time, 'sleep'):
        guard.check_responses(ping)
    assert len(guard.MODELS) == 22
    assert ids == list(guard.MODELS) * 3


@pytest.mark.parametrize('failure', [(0, -3001, 0), (0, -3002, 0), (4150, 0, 128), (260, 0, 0)])
def test_device_error_blocks_bringup(failure):
    with patch.object(guard.time, 'sleep'), pytest.raises(RuntimeError, match='ID 32:'):
        guard.check_responses(lambda i: failure if i == 32 else (guard.MODELS[i], 0, 0))


def test_loss_of_both_bridges_after_first_round():
    calls = 0

    def ping(device):
        nonlocal calls
        calls += 1
        if calls > 22 and device in (110, 140):
            return 0, -3001, 0
        return guard.MODELS[device], 0, 0

    with patch.object(guard.time, 'sleep'), pytest.raises(RuntimeError, match='round 2.*Both HX5'):
        guard.check_responses(ping)
    assert calls == 44

from pathlib import Path

import numpy as np

from sru_nav_go2.model import LearningModel


def test_local_onnx_models_smoke():
    models = Path(__file__).parents[1] / 'models'
    model = LearningModel(
        str(models / 'vae_encoder.onnx'),
        str(models / 'nav_policy.onnx'),
        policy_scale=[0.6, 0.3, 0.6],
        intra_op_num_threads=1,
    )
    command, action, target = model.predict(
        [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, -1.0],
        [0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0, 0.0], np.ones((48, 64), dtype=np.float32), True)
    assert command.shape == (3,)
    assert action.shape == (3,)
    assert target.shape[-1] == 3
    assert np.isfinite(command).all()
    assert np.abs(command[0]) <= 0.6
    assert np.abs(command[1]) <= 0.3
    assert np.abs(command[2]) <= 0.6

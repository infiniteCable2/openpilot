import base64
import pickle
import unittest
from unittest.mock import MagicMock, Mock, mock_open, patch

import numpy as np
from tinygrad.tensor import Tensor

from openpilot.common.parameterized import parameterized
from openpilot.selfdrive.modeld import modeld as stock
from openpilot.sunnypilot.modeld_v2 import modeld as sunny


def make_model(runner):
  # Exercise the real queue allocation and ModelState.run with a small CPU model.
  spec = ((4, 1), 'float32', 'CPU')
  inputs = {'new_img': ((1,), 'uint8', 'CPU'), 'state_feat_q': spec, 'desire': ((8,), 'float32', 'CPU'),
            'traffic_convention': ((2,), 'float32', 'CPU'), 'action_t': ((2,), 'float32', 'CPU')}
  outputs = {'outputs': ((1, 1), 'float32', 'CPU'), 'next_state_feat_q': spec}
  metadata = {'metadata': {'output_slices': base64.b64encode(pickle.dumps({})).decode()},
              'output_shapes': {name: shape for name, (shape, _, _) in outputs.items()}}
  run = Mock(input_names=[])
  jit = {'run': run, 'input_specs': inputs, 'output_specs': outputs, 'metadata': metadata}
  with patch.object(stock.ModelStateBase, '__init__', return_value=None):
    if runner == 'stock':
      with (patch.object(stock, 'load_oob', return_value=jit), patch.object(stock, 'open', mock_open(), create=True),
            patch.object(stock.pickle, 'load', return_value={'run': Mock()}), patch.object(stock, 'lower_and_compile'),
            patch.object(stock, 'compile_copy', side_effect=lambda tensor: tensor.realize)):
        model = stock.ModelState(128, 64, False)
      queues = model
    else:
      with (patch.object(sunny, 'get_active_bundle', return_value=None), patch.object(sunny, '_find_driving_pkl', return_value='cpu.pkl'),
            patch.object(sunny, 'load_model', return_value=jit)):
        model = sunny.ModelState(128, 64, False)
      queues = model.adapter
  model.parser = Mock()
  model.parser.parse_outputs.return_value = {}

  def shift_queue(state_feat_q, output_buffers, **kwargs):
    state = state_feat_q.numpy().copy()
    shifted = np.roll(state, -1, axis=0)
    shifted[-1] = run.call_count
    output_buffers['next_state_feat_q'].assign(Tensor(shifted, device='CPU')).realize()
    np.testing.assert_array_equal(state_feat_q.numpy(), state)

  run.side_effect = shift_queue
  return model, queues


def run_frame(model):
  frame = np.zeros(128 * 96, dtype=np.uint8)
  frames = dict.fromkeys(('img', 'big_img'), frame)
  transforms = dict.fromkeys(frames, np.eye(3, dtype=np.float32))
  sizes = {'desire': 8, 'desire_pulse': 8, 'traffic_convention': 2, 'action_t': 2}
  inputs = {key: np.zeros(size, dtype=np.float32) for key, size in sizes.items()}
  model.run(frames, transforms, inputs)


class TestNativeStateQueue(unittest.TestCase):
  @parameterized.expand(['stock', 'sunny'])
  def test_state_advances_once_per_frame(self, runner):
    model, queues = make_model(runner)
    current = queues.input_queues['state_feat_q']
    other = queues.outputs['next_state_feat_q']
    for frame in range(1, 10):
      run_frame(model)
      current, other = other, current
      assert queues.input_queues['state_feat_q'] is current
      assert queues.outputs['next_state_feat_q'] is other
      np.testing.assert_array_equal(current.numpy().ravel(), np.maximum(0, np.arange(frame - 3, frame + 1)))

  @parameterized.expand([(runner, error) for runner in ('stock', 'sunny') for error in ('chestnut failed', 'model output not finite')])
  def test_failed_gpu_frame_does_not_advance_state(self, runner, error):
    model, queues = make_model(runner)
    run_frame(model)
    current = queues.input_queues['state_feat_q']
    model.chestnut = True
    device = MagicMock()
    device.__getitem__.return_value.error_state.host.view.return_value = [int(error == 'chestnut failed')]
    if error == 'model output not finite':
      queues.outputs['outputs'].assign(float('nan')).realize()
    with patch.object(stock if runner == 'stock' else sunny, 'Device', device), self.assertRaisesRegex(RuntimeError, error):
      run_frame(model)
    assert queues.input_queues['state_feat_q'] is current
    np.testing.assert_array_equal(current.numpy().ravel(), [0, 0, 0, 1])

  @parameterized.expand(['stock', 'sunny'])
  def test_warmup_resets_live_state(self, runner):
    model, queues = make_model(runner)
    model.warmup()
    np.testing.assert_array_equal(queues.input_queues['state_feat_q'].numpy(), 0)
    run_frame(model)
    np.testing.assert_array_equal(queues.input_queues['state_feat_q'].numpy().ravel(), [0, 0, 0, 2])

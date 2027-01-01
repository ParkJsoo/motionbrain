"""개략 3D 모형에서 접촉과 통과를 혼동하지 않는다."""
import unittest

import numpy as np

try:
    from learning import pick_contact as contact
except ModuleNotFoundError as exc:
    if exc.name != 'mujoco':
        raise
    contact = None


@unittest.skipIf(contact is None, 'MuJoCo required')
class ContactTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene = contact.Scene(chain=[[1564,593],[1587,257],[1211,412],[880,629.5]],
                                  box=[757,648,62,197], shoulder=214.98, depth=7,
                                  near=[4,81,130,38,30,7])
        cls.angles, cls.size, _ = contact.anchor(cls.scene)
        cls.model = contact.model_for(cls.size)

    def trial(self, move, center, passed=True):
        path = np.linspace(np.zeros(4), move, 31)
        return contact.inspect(self.model, self.angles, [*center, self.size[2]/2], path, passed)

    def test_nominal_alignment_and_miss(self):
        move = [0,-16,0,18]
        self.assertEqual(self.trial(move, [.215,0]), 'close_bilateral')
        self.assertEqual(self.trial(move, [.215,.1]), 'close_miss')
        self.assertEqual(self.trial(move, [.215,0], False), 'optical_hold')

    def test_collision_preempts_closing(self):
        self.assertEqual(self.trial([0,-16,0,18], [.215,.023]), 'approach_early_jaw')
        self.assertEqual(self.trial([0,-25,0,0], [.18,.1]), 'approach_table')
        self.assertEqual(self.trial([0,10,0,0], [.2,0]), 'approach_limit')

    def test_trajectory_integrity(self):
        paths = np.zeros((1,31,100,4))
        mask = np.zeros((1,100), bool)
        for frames, passed in [(paths[:,1:], mask), (paths, mask.astype(int)),
                               (paths+np.nan, mask), (paths+.01, mask)]:
            with self.assertRaises(ValueError):
                contact.evaluate(self.scene, frames, passed, ['current'])

    def test_reordered_pass_mask_with_same_totals_is_rejected(self):
        import hashlib
        import json
        from pathlib import Path
        from tempfile import TemporaryDirectory
        digest = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
        with TemporaryDirectory() as folder:
            root = Path(folder)
            scene = root/'scene.json'
            scene.write_text(json.dumps(vars(self.scene)))
            paths = np.zeros((1,31,100,4))
            passed = np.zeros((1,100), dtype=bool)
            passed[0,1] = True
            mask = root/'mujoco-passed.npz'
            np.savez(mask, cases=['current'], passed=passed)
            np.savez(root/'actions.npz', cases=['current'], targets=paths)
            np.savez(root/'mujoco.npz', cases=['current'], paths=paths)
            (root/'result.json').write_text(json.dumps(dict(
                sha256=[digest(scene)], mujoco=dict(current=dict(preclose=1)),
                artifacts={p.name:digest(p) for p in root.glob('*.npz')})))
            contact.load_batch(scene, root, 'mujoco')
            np.savez(mask, cases=['current'], passed=passed[:,::-1])
            with self.assertRaisesRegex(ValueError, 'contact_artifact_mismatch'):
                contact.load_batch(scene, root, 'mujoco')

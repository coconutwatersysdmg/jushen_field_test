"""Validate the new training checkpoint format and reject accidental old weights."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import numpy as np
import torch

from algorithm_modules.point_cloud_segment_module.inference import (
    DEFAULT_NUM_PART, DEFAULT_NUM_POINT, PointNet2Segmenter,
)
from algorithm_modules.point_cloud_segment_module.models.pointnet2_part_seg_msg import get_model


class FiveLabelCheckpointTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.folder = TemporaryDirectory()
        cls.weights = get_model(5, normal_channel=False).state_dict()

    @classmethod
    def tearDownClass(cls):
        cls.folder.cleanup()

    def test_training_checkpoint_including_numpy_metrics_loads_all_weights(self):
        path = Path(self.folder.name) / 'training.pth'
        torch.save(dict(epoch=147, model_state_dict=self.weights,
                        deck_avg_iou=np.float64(.9878), optimizer_state_dict={},
                        selection_metric='mean_global_iou_labels_2_3'), path)
        segmenter = PointNet2Segmenter(str(path), device='cpu')
        self.assertEqual(segmenter.num_point, 16384)
        self.assertEqual(DEFAULT_NUM_POINT, 16384)
        self.assertEqual(DEFAULT_NUM_PART, 5)
        self.assertEqual(segmenter.model.conv2.out_channels, 5)
        self.assertEqual(segmenter.checkpoint_metadata['epoch'], 147)
        for key, value in self.weights.items():
            self.assertTrue(torch.equal(segmenter.model.state_dict()[key], value), key)
        self.assertFalse(segmenter.model.training)

    def test_plain_five_label_state_dict_is_still_supported(self):
        path = Path(self.folder.name) / 'weights.pth'
        torch.save(self.weights, path)
        self.assertEqual(PointNet2Segmenter(str(path), device='cpu').model.conv2.out_channels, 5)

    def test_four_label_checkpoint_is_rejected_before_inference(self):
        old = dict(self.weights)
        old['conv2.weight'] = old['conv2.weight'][:4]
        old['conv2.bias'] = old['conv2.bias'][:4]
        path = Path(self.folder.name) / 'old.pth'
        torch.save(old, path)
        with self.assertRaisesRegex(ValueError, '五分类'):
            PointNet2Segmenter(str(path), device='cpu')

    def test_invalid_coordinates_are_rejected_before_normalization(self):
        for xyz in (np.empty((0, 3)), np.array([[0., np.nan, 1.]]), np.array([[0., 1., np.inf]])):
            with self.assertRaises(ValueError):
                PointNet2Segmenter._validate_xyz(xyz)


if __name__ == '__main__':
    unittest.main()

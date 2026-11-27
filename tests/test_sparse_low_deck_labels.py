"""Model labels pass to geometry unchanged, including sparse label 3 and label 4."""
import unittest
from unittest.mock import patch
import numpy as np

from algorithm_modules.point_cloud_segment_module import point_cloud_pipeline as p


class SparseLowDeckLabelTests(unittest.TestCase):
    def test_low_deck_labels_are_never_merged_by_point_count(self):
        for count in (0, 1, 10000, 29999, 30000, 30001):
            with self.subTest(count=count):
                labels = np.r_[np.array([0, 1, 2, 2, 4], np.int32), np.full(count, 3, np.int32)]
                xyz = np.zeros((len(labels), 3), np.float32)
                before = labels.copy()
                result = dict(label_2=None, label_3=None, geometry_status='unsupported', geometry_failures=[])
                with patch('algorithm_modules.point_cloud_segment_module.shared_deck_geometry.process_shared_decks_timed',
                           return_value=(result, [], 0.)) as geometry:
                    actual, _, _ = p.process_segmented_points_timed(xyz, labels, p.PipelineConfig())
                np.testing.assert_array_equal(geometry.call_args.args[1], before)
                np.testing.assert_array_equal(labels, before)
                self.assertNotIn('label_correction', actual)


if __name__ == '__main__':
    unittest.main()

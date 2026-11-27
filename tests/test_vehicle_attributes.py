"""Attributes survive the complete algorithm/service path, even if corners fail."""
import json
import unittest
from unittest.mock import patch
import numpy as np

from algorithm_modules.point_cloud_segment_module import point_cloud_pipeline as p
from algorithm_modules.point_cloud_segment_module.vehicle_attributes import classify_vehicle_attributes
from services.point_cloud_processing_service import PointCloudProcessingService
from services.vehicle_attribute_display import vehicle_attribute_rows, vehicle_attribute_summary
from tests.test_front_board_detector import scene
from tests.test_label4_support_detector import fixture


class VehicleAttributeTests(unittest.TestCase):
    def test_single_deck_front_posts_and_support_not_applicable(self):
        xyz, labels = scene('low', sparse_posts=True)
        result = classify_vehicle_attributes(xyz, labels)
        self.assertEqual(result['board_type'], 'single_board')
        self.assertFalse(result['is_high_low_board'])
        self.assertTrue(result['has_front_board'])
        self.assertIsNone(result['has_temporary_support'])
        self.assertEqual(result['temporary_support']['category'], 'not_applicable')

    def test_plain_joint_is_high_low_but_without_support(self):
        result = classify_vehicle_attributes(*fixture('step'))
        self.assertEqual(result['board_type'], 'high_low_board')
        self.assertTrue(result['is_high_low_board'])
        self.assertFalse(result['has_temporary_support'])
        self.assertFalse(result['has_front_board'])  # Operator rule: no label 1 means no front board.

    def test_supported_joint_is_high_low_with_support(self):
        result = classify_vehicle_attributes(*fixture('block'))
        self.assertTrue(result['has_temporary_support'])

    def test_even_one_label3_point_is_not_silently_reassigned(self):
        xyz, labels = scene('low')
        labels[0] = 3
        result = classify_vehicle_attributes(xyz, labels)
        self.assertEqual(result['board_type'], 'high_low_board')
        self.assertEqual(result['label_counts']['3'], 1)
        self.assertTrue(result['temporary_support']['requires_review'])

    def test_attributes_remain_available_when_corner_geometry_is_unsupported(self):
        xyz, labels = fixture('block')
        before_xyz, before_labels = xyz.copy(), labels.copy()
        failure = dict(label_2=None, label_3=None, geometry_status='unsupported', geometry_failures=[])
        with patch('algorithm_modules.point_cloud_segment_module.shared_deck_geometry.process_shared_decks_timed',
                   return_value=(failure, [], 0.)) as geometry:
            raw, _, _ = p.process_segmented_points_timed(xyz, labels, p.PipelineConfig())
        self.assertTrue(geometry.call_args.kwargs['transition_detection']['has_temporary_support'])
        self.assertTrue(raw['has_temporary_support'])
        normalized = PointCloudProcessingService.normalize_result(raw)
        self.assertFalse(normalized['success'])
        self.assertEqual(normalized['board_count'], 0)
        self.assertEqual(normalized['board_mode'], 'high_low_board')
        self.assertTrue(normalized['is_high_low_board'])
        self.assertTrue(normalized['has_temporary_support'])
        self.assertFalse(normalized['has_front_board'])
        self.assertIn('高低板', vehicle_attribute_summary(normalized))
        self.assertIn('前挡板：无', vehicle_attribute_summary(normalized))
        json.dumps(raw, allow_nan=False)
        json.dumps(normalized, allow_nan=False)
        np.testing.assert_array_equal(xyz, before_xyz)
        np.testing.assert_array_equal(labels, before_labels)

    def test_display_distinguishes_missing_unknown_false_and_not_applicable(self):
        self.assertEqual(vehicle_attribute_rows({})[1][1], '待识别')
        result = {'vehicle_classification': dict(board_type='single_board',
                  front_board=dict(has_front_board=False),
                  temporary_support=dict(category='not_applicable', has_temporary_support=None))}
        self.assertEqual(vehicle_attribute_rows(result),
                         [('板型', '单板'), ('前挡板', '无'), ('临时支撑物', '不适用（单板）')])


if __name__ == '__main__':
    unittest.main()

import unittest
import numpy as np
from algorithm_modules.point_cloud_segment_module.attribute_detectors.front_board_detector import classify_front_board, DetectorConfig


def scene(kind='low', cab=False, sparse_posts=False, raised=False):
    x, y = np.meshgrid(np.linspace(-1200, 1200, 49), np.linspace(0, 8000, 161))
    floor_z = np.where(y < 2000, 1200., 800.) if raised else np.full_like(x, 1000.)
    floor = np.c_[x.ravel(), y.ravel(), floor_z.ravel()]
    base_z = 1200. if raised else 1000.
    rx, rh = np.meshgrid(np.linspace(-1150, 1150, 101), np.linspace(0, 150 if kind == 'low' else 1300, 81))
    red = np.c_[rx.ravel(), np.full(rx.size, -50), base_z + rh.ravel()]
    if sparse_posts:
        h = np.linspace(0, 1500, 41)
        red = np.vstack([red, np.c_[np.full(41, -900), np.full(41, -50), base_z + h],
                         np.c_[np.full(41, 900), np.full(41, -50), base_z + h]])
    if cab:
        cx, ch = np.meshgrid(np.linspace(-1100, 1100, 41), np.linspace(-500, 2000, 61))
        red = np.vstack([red, np.c_[cx.ravel(), np.full(cx.size, -1700), base_z + ch.ravel()]])
    xyz = np.vstack([floor, red])
    labels = np.r_[np.full(len(floor), 2), np.ones(len(red))].astype(int)
    return xyz, labels


class DetectionTests(unittest.TestCase):
    def test_low_lip_and_tall_detached_cab_is_no_front_board(self):
        xyz, labels = scene(cab=True)
        result = classify_front_board(xyz, labels)
        self.assertEqual(result['category'], 'none')
        self.assertLess(result['height_q98_mm'], 180)
        self.assertGreater(result['excluded_red_points'], 2000)

    def test_tall_continuous_panel_is_present(self):
        xyz, labels = scene('tall')
        result = classify_front_board(xyz, labels)
        self.assertEqual(result['category'], 'has')
        self.assertGreater(result['supported_height_mm'], 1200)

    def test_tiny_fraction_of_tall_posts_still_counts_as_present(self):
        xyz, labels = scene(sparse_posts=True, cab=True)
        result = classify_front_board(xyz, labels)
        self.assertLess(result['height_q98_mm'], 250)
        self.assertEqual(result['category'], 'has')
        self.assertEqual(result['evidence_type'], 'local_posts')

    def test_isolated_high_noise_does_not_become_a_post(self):
        xyz, labels = scene()
        noise = np.array([[u, -50, h] for u, h in [(-900, 1700), (-300, 2400), (0, 3000), (500, 2100), (950, 2600)]])
        result = classify_front_board(np.vstack([xyz, noise]), np.r_[labels, np.ones(5)])
        self.assertEqual(result['category'], 'none')

    def test_rotation_tilt_and_translation_do_not_change_category(self):
        xyz, labels = scene(sparse_posts=True, cab=True)
        az, ax = np.deg2rad(73), np.deg2rad(5)
        rz = np.array([[np.cos(az), -np.sin(az), 0], [np.sin(az), np.cos(az), 0], [0, 0, 1]])
        rx = np.array([[1, 0, 0], [0, np.cos(ax), -np.sin(ax)], [0, np.sin(ax), np.cos(ax)]])
        result = classify_front_board(xyz @ (rz @ rx).T + [1000000, -2000000, 3300000], labels)
        self.assertEqual(result['category'], 'has')

    def test_raised_front_floor_uses_local_reference(self):
        xyz, labels = scene('tall', raised=True)
        result = classify_front_board(xyz, labels)
        self.assertEqual(result['category'], 'has')
        self.assertGreater(result['supported_height_mm'], 1200)

    def test_missing_semantic_support_requires_review(self):
        xyz, labels = scene()
        labels[labels == 2] = 0
        self.assertEqual(classify_front_board(xyz, labels)['category'], 'review')

    def test_low_deck_alone_cannot_replace_missing_green_front_reference(self):
        xyz, labels = scene('tall')
        labels[labels == 2] = 3
        self.assertEqual(classify_front_board(xyz, labels)['category'], 'review')

    def test_invalid_geometric_parameters_are_rejected(self):
        with self.assertRaises(ValueError):
            DetectorConfig(grid_mm=0)
        with self.assertRaises(ValueError):
            DetectorConfig(height_threshold_mm=-1)

    def test_short_sparse_but_continuous_post_counts_as_present(self):
        xyz, labels = scene()
        heights = np.arange(0, 451, 50)
        post = np.c_[np.full(len(heights), 900), np.full(len(heights), -50), 1000 + heights]
        result = classify_front_board(np.vstack([xyz, post]), np.r_[labels, np.ones(len(post))])
        self.assertEqual(result['category'], 'has')

    def test_lower_height_threshold_also_lowers_support_requirement(self):
        xyz, labels = scene('tall')
        red = labels == 1
        xyz[red, 2] = 1000 + (xyz[red, 2] - 1000) * 250 / 1300
        result = classify_front_board(xyz, labels, DetectorConfig(height_threshold_mm=200))
        self.assertEqual(result['category'], 'has')


if __name__ == '__main__':
    unittest.main()

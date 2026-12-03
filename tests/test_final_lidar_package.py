"""Contracts for the user's final local lidar workflow; no hardware access."""
import importlib
import importlib.util
import json
from pathlib import Path
from dataclasses import replace
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import numpy as np
from algorithm_modules.lidar_point_cloud_module import point_cloud_pipeline as p
from algorithm_modules.lidar_point_cloud_module import board_type_ransac as routing

ROOT=Path(__file__).resolve().parents[1]
PACKAGE='algorithm_modules.lidar_point_cloud_module'

class ConditionalHeadReferenceTests(unittest.TestCase):
    def guard(self,points,line,limit=3.):
        spec=importlib.util.find_spec(PACKAGE+'.head_reference')
        self.assertIsNotNone(spec,'The selected conditional head fit is not packaged')
        return importlib.import_module(PACKAGE+'.head_reference').conditional_head_refit(
            points,line,distance_mm=30.,angle_limit_deg=limit)

    def test_in_range_line_is_preserved_exactly_including_intercept(self):
        for angle in (-3.,-2.2,0.,2.8,3.):
            normal=np.array([np.cos(np.deg2rad(angle)),np.sin(np.deg2rad(angle))])
            line=np.r_[normal,1234.567890123]
            actual,report=self.guard(np.array([[0.,0.],[1.,100.]]),line)
            np.testing.assert_array_equal(actual,line)
            self.assertFalse(report['refit_applied'])
            self.assertEqual(report['status'],'original_fit_retained')

    def test_outside_line_is_refitted_from_candidates_not_rotated_in_place(self):
        v=np.linspace(-1500.,1500.,101)
        bad=np.c_[np.tan(np.deg2rad(8.8))*v,v]
        good_v=np.linspace(-1450.,1450.,81)
        good=np.c_[1000.+np.tan(np.deg2rad(.4))*good_v,good_v]
        points=np.vstack([bad,good]);original=points.copy()
        old=np.array([np.cos(np.deg2rad(-8.8)),np.sin(np.deg2rad(-8.8)),0.])
        line,report=self.guard(points,old)
        self.assertTrue(report['refit_applied'])
        self.assertLessEqual(abs(np.degrees(np.arctan2(line[1],line[0]))),3.+1e-8)
        self.assertGreater(abs(line[2]),500.,'Must refit position as well as direction')
        np.testing.assert_array_equal(points,original)

    def test_recorded_bad_head_reproduces_reviewed_selected_result(self):
        fixture=json.loads((ROOT/'tests/fixtures/lidar_head_direction_cases.json').read_text(encoding='utf-8'))
        for case in fixture:
            line,report=self.guard(np.asarray(case['candidates']),np.asarray(case['original_line']))
            if case['should_refit']:
                self.assertTrue(report['refit_applied'])
                self.assertAlmostEqual(np.degrees(np.arctan2(line[1],line[0])),-.375,places=6)
            else:
                np.testing.assert_array_equal(line,case['original_line'])
                self.assertFalse(report['refit_applied'])

    def test_no_supported_direction_is_reported_without_inventing_line(self):
        points=np.array([[-1000.,-1500.],[1000.,1500.]])
        old=p.line_from_two_points(*points)
        line,report=self.guard(points,old)
        self.assertIsNone(line)
        self.assertTrue(report['requires_review'])

class FinalPipelineConfigurationTests(unittest.TestCase):
    def test_manifest_text_hash_survives_git_line_ending_conversion(self):
        from tools.verify_lidar_package import asset_sha256
        with TemporaryDirectory() as folder:
            unix=Path(folder)/'unix.py';windows=Path(folder)/'windows.py'
            unix.write_bytes(b'first\nsecond\n');windows.write_bytes(b'first\r\nsecond\r\n')
            self.assertEqual(asset_sha256(unix,'text_lf'),asset_sha256(windows,'text_lf'))
            self.assertNotEqual(asset_sha256(unix),asset_sha256(windows))

    def test_system_and_service_forward_the_selected_angle_policy(self):
        from services.point_cloud_processing_service import PointCloudProcessingService
        from config.system_config import get_system_config
        self.assertEqual(getattr(p.PipelineConfig(),'head_transverse_angle_limit_deg',None),3.)
        self.assertTrue(getattr(p.PipelineConfig(),'geometry_floor_isolation_filter',False))
        settings=get_system_config()['point_cloud']
        self.assertEqual(settings.get('head_transverse_angle_limit_deg'),3.)
        service=PointCloudProcessingService.__new__(PointCloudProcessingService)
        service._pipeline=None;service.pc_cfg={'head_transverse_angle_limit_deg':2.5,'geometry_floor_isolation_filter':False}
        service.device='cpu';service.progress_callback=None
        with TemporaryDirectory() as folder:
            service.checkpoint_path=Path(folder)/'model.pth';service.checkpoint_path.write_bytes(b'test')
            with patch.object(p,'PointCloudPipeline',side_effect=lambda **kw:SimpleNamespace(config=kw['config'])):
                config=service._ensure_pipeline().config
        self.assertEqual(config.head_transverse_angle_limit_deg,2.5)
        self.assertFalse(config.geometry_floor_isolation_filter)

    def test_both_checkpoints_and_ransac_are_owned_by_the_software(self):
        from services.point_cloud_processing_service import DEFAULT_CHECKPOINT
        self.assertTrue(DEFAULT_CHECKPOINT.resolve().is_relative_to(ROOT))
        self.assertTrue(DEFAULT_CHECKPOINT.is_file())
        self.assertTrue((DEFAULT_CHECKPOINT.parent/'singleboard_best_model.pth').is_file())
        self.assertTrue(Path(routing.__file__).resolve().is_relative_to(ROOT))

    def test_rotations_are_rigid_and_match_the_existing_world_transform(self):
        xyz=np.array([[1000.,2000.,1500.],[3000.,-4000.,1100.],[-100.,8000.,300.]])
        world=p.radar_to_world(p.rotate_extracted_truck_xyz(xyz,-1.))
        angle=np.deg2rad(-91.7);c,s=np.cos(angle),np.sin(angle)
        expected=xyz.copy();expected[:,:2]=xyz[:,:2]@np.array([[c,s],[-s,c]])+[13939,7715]
        np.testing.assert_allclose(world,expected,atol=1e-8)
        np.testing.assert_array_equal(world[:,2],xyz[:,2])

class FloorFilterAndRoutingTests(unittest.TestCase):
    def test_geometry_filter_retains_raw_labels_and_only_removes_tiny_remote_floor(self):
        spec=importlib.util.find_spec(PACKAGE+'.floor_outlier_filter')
        self.assertIsNotNone(spec,'Reviewed geometry filter must be inside the software')
        screen=importlib.import_module(PACKAGE+'.floor_outlier_filter').screen_floor_outliers
        x,y=np.meshgrid(np.arange(0,2001,50),np.arange(0,1001,50))
        xyz=np.vstack([np.c_[x.ravel(),y.ravel(),np.full(x.size,1000.)],
                       [10000,10000,1000],[12000,12000,1000]])
        labels=np.r_[np.full(len(xyz)-1,2),4];a,b=xyz.copy(),labels.copy()
        keep,report=screen(xyz,labels)
        self.assertFalse(keep[-2]);self.assertTrue(keep[-1])
        self.assertEqual(report['removed_total'],1)
        np.testing.assert_array_equal(xyz,a);np.testing.assert_array_equal(labels,b)
        sparse=np.array([[0,0,1],[1000,0,1],[0,1000,1]],float)
        self.assertTrue(screen(sparse,np.full(3,2))[0].all())

    def test_vertical_front_board_is_not_a_second_deck(self):
        x,y=np.meshgrid(np.linspace(500,3500,60),np.linspace(1000,11000,100))
        floor=np.c_[x.ravel(),y.ravel(),np.full(x.size,1100.)]
        x,z=np.meshgrid(np.linspace(500,3500,60),np.linspace(1100,3000,50))
        front=np.c_[x.ravel(),np.full(x.size,11000.),z.ravel()]
        result=routing.classify_board(np.vstack([floor,front]))
        self.assertEqual(result['board_type'],'single_board')
        self.assertTrue(result['rejected_nonhorizontal'])

    def test_two_horizontal_decks_route_to_high_low(self):
        x,y=np.meshgrid(np.linspace(500,3500,60),np.linspace(1000,6500,80))
        low=np.c_[x.ravel(),y.ravel(),np.full(x.size,1100.)]
        x,y=np.meshgrid(np.linspace(500,3500,60),np.linspace(7000,11000,40))
        high=np.c_[x.ravel(),y.ravel(),np.full(x.size,1500.)]
        result=routing.classify_board(np.vstack([low,high]))
        self.assertEqual(result['board_type'],'high_low_board')
        self.assertEqual(result['sampled_points'],4096)
        self.assertFalse(result['uses_deep_learning'])

if __name__=='__main__':unittest.main()

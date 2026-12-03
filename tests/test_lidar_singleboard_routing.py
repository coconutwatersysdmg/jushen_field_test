from dataclasses import replace
from types import SimpleNamespace
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
import numpy as np
import torch
from algorithm_modules.lidar_point_cloud_module import point_cloud_pipeline as p
from algorithm_modules.lidar_point_cloud_module import shared_deck_geometry as geometry


class SingleBoardRoutingTests(unittest.TestCase):
    def test_single_board_loads_three_class_model_once_and_keeps_legacy_branch(self):
        calls=[]
        def factory(**kwargs):
            calls.append(kwargs)
            return SimpleNamespace(num_part=3 if kwargs['checkpoint_path']=='single.pth' else 5,
                                   num_point=kwargs['num_point'],device='cpu',num_votes=1)
        pipe=p.PointCloudPipeline(checkpoint_path='five.pth',single_board_checkpoint_path='single.pth',
                                  device='cpu',segmenter_factory=factory)
        legacy=pipe.segmenter
        pipe._select_board_segmenter('single_board')
        self.assertEqual(pipe.segmenter.num_part,3)
        self.assertEqual(pipe.segmenter.num_point,98304)
        single=pipe.segmenter
        pipe._select_board_segmenter('single_board')
        self.assertIs(pipe.segmenter,single)
        self.assertEqual(len(calls),2)
        pipe._select_board_segmenter('high_low_board')
        self.assertIs(pipe.segmenter,legacy)

    def test_three_class_full_coverage_returns_each_source_point_prediction(self):
        class Probe(torch.nn.Module):
            def forward(self,xyz,cls):
                scores=torch.full((1,xyz.shape[-1],3),-10.)
                labels=(xyz[:,0,:]>0).long()+1
                scores.scatter_(2,labels.unsqueeze(2),0.)
                return scores,None
        pipe=p.PointCloudPipeline.__new__(p.PointCloudPipeline)
        pipe.config=replace(p.PipelineConfig(),pointnet_num_point=64)
        pipe.segmenter=SimpleNamespace(model=Probe(),device='cpu',num_votes=1,num_point=64,num_part=3)
        xyz=np.random.default_rng(3).normal(size=(181,3)).astype(np.float32)
        labels,counts,stats=pipe.segment_xyz_full_coverage(xyz)
        np.testing.assert_array_equal(labels,(xyz[:,0]>xyz[:,0].mean()).astype(int)+1)
        self.assertEqual(stats['num_part'],3)
        self.assertEqual(set(counts),{0,1,2})
        self.assertTrue(stats['all_points_directly_predicted'])

    def test_two_points_fit_a_line_despite_old_25_inlier_threshold(self):
        line=p.ransac_fit_line_2d(np.array([[1.,2.],[11.,7.]]),p.PipelineConfig(),np.random.default_rng(1))
        self.assertIsNotNone(line)
        np.testing.assert_allclose(p.line_distances(np.array([[1.,2.],[11.,7.]]),line),0,atol=1e-8)

    def test_four_measured_corners_fit_plane_and_all_four_edges(self):
        xyz=np.array([[1000.,-1000.,1300.],[1000.,1500.,1300.],
                      [13000.,-1000.,1300.],[13000.,1500.,1300.]])
        result,_,_=geometry.process_shared_decks_timed(xyz,np.full(4,2),p.PipelineConfig())
        self.assertIsNotNone(result['label_2'],result)
        fit=result['label_2']['geometry_fit']
        self.assertEqual(set(fit['lines']),{'u_min','u_max','v_min','v_max'})
        self.assertEqual(len(fit['intersections']),4)

    def test_service_uses_current_lidar_module_path(self):
        from services.point_cloud_processing_service import DEFAULT_CHECKPOINT
        self.assertIn('lidar_point_cloud_module',DEFAULT_CHECKPOINT.parts)

    def test_coincident_floor_points_do_not_invent_four_edges(self):
        result,_,_=geometry.process_shared_decks_timed(np.zeros((4,3)),np.full(4,2),p.PipelineConfig())
        self.assertIsNone(result['label_2'])
        self.assertEqual(result['geometry_status'],'unsupported')

    def test_file_flow_routes_before_prediction_and_exports_three_class_labels(self):
        xyz=np.random.default_rng(4).uniform((1000.,-1000.,1100.),(9000.,1500.,1200.),(100,3)).astype(np.float32)
        events=[]
        class Probe(torch.nn.Module):
            def forward(self,points,cls):
                events.append('predict')
                scores=torch.full((1,points.shape[-1],3),-10.);scores[:,:,2]=0.
                return scores,None
        def factory(**kwargs):
            kind=3 if kwargs['checkpoint_path']=='single.pth' else 5
            events.append('load'+str(kind))
            return SimpleNamespace(model=Probe(),num_part=kind,num_point=kwargs['num_point'],num_votes=1,
                                   device='cpu',checkpoint_path=kwargs['checkpoint_path'])
        def route(points):
            np.testing.assert_array_equal(points,xyz);events.append('route')
            return dict(board_type='single_board',geometry_seconds=.001,planes=[],rejected_nonhorizontal=[])
        config=replace(p.PipelineConfig(),single_board_num_point=64,pointnet_num_point=32)
        pipe=p.PointCloudPipeline(config=config,checkpoint_path='five.pth',single_board_checkpoint_path='single.pth',segmenter_factory=factory)
        raw=dict(label_2=None,label_3=None,geometry_status='unsupported',vehicle_classification=dict(board_type='unknown'))
        with TemporaryDirectory(prefix='lidar_route_test_') as name:
            with patch.object(p,'read_point_cloud',return_value=object()), \
                 patch.object(p,'preprocess_point_cloud_timed',return_value=(SimpleNamespace(points=xyz),{},{})), \
                 patch('algorithm_modules.lidar_point_cloud_module.board_type_ransac.classify_board',side_effect=route), \
                 patch.object(p,'process_segmented_points_timed',return_value=(raw,[],0.)), \
                 patch('services.vehicle_attribute_display.vehicle_attribute_summary',return_value='test'):
                result=pipe.process_file('example.pcd',name)
            self.assertLess(events.index('route'),events.index('load3'))
            self.assertLess(events.index('load3'),events.index('predict'))
            self.assertEqual(result['result']['board_type'],'single_board')
            self.assertEqual(result['segmentation_model']['num_part'],3)
            saved=np.loadtxt(result['segmented_cloud_path'])
            self.assertEqual(len(saved),len(xyz))
            np.testing.assert_array_equal(saved[:,3],2)


if __name__=='__main__':unittest.main()

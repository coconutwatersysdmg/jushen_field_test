from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch
import unittest
import numpy as np
import torch
from services.radar_runtime import ResidentRadarRuntime
from algorithm_modules.point_cloud_segment_module.gpu_plane_scoring import plane_support_counts_cuda


class ResidentRuntimeTests(unittest.TestCase):
    def setUp(self):
        self.folder=TemporaryDirectory();self.addCleanup(self.folder.cleanup)
        self.path=Path(self.folder.name)/'model.pth';self.path.write_bytes(b'model')
        self.loads=[];self.progress=[]
        outer=self
        class Service:
            def __init__(self,progress_callback):
                outer.loads.append(1);self.checkpoint_path=outer.path;self.progress_callback=progress_callback
                self._pipeline=SimpleNamespace(progress_callback=progress_callback,segmenter=SimpleNamespace(device='cpu'))
            def _ensure_pipeline(self):return self._pipeline
            def process_file(self,path,result_tag):
                if self.progress_callback:self.progress_callback(50,path)
                return dict(success=True,pcd_path=path)
        self.service_patch=patch('services.point_cloud_processing_service.PointCloudProcessingService',Service)
        self.service_patch.start();self.addCleanup(self.service_patch.stop)
        self.runtime=ResidentRadarRuntime()

    def test_new_requests_reuse_a_single_loaded_model_and_release_progress_callbacks(self):
        first=self.runtime.process_file('first.pcd',progress=lambda *args:self.progress.append(args))
        second=self.runtime.process_file('second.pcd')
        self.assertEqual(len(self.loads),1)
        self.assertFalse(first['model_runtime']['reused'])
        self.assertTrue(second['model_runtime']['reused'])
        self.assertEqual(second['model_runtime']['model_load_count'],1)
        self.assertIsNone(self.runtime._service.progress_callback)
        self.assertIsNone(self.runtime._service._pipeline.progress_callback)

    def test_preload_is_reused_by_first_processing_request(self):
        self.runtime.prepare()
        result=self.runtime.process_file('first.pcd')
        self.assertTrue(result['model_runtime']['reused'])
        self.assertEqual(len(self.loads),1)

    def test_replacing_checkpoint_loads_the_new_weights(self):
        self.runtime.prepare();self.path.write_bytes(b'new model bytes')
        self.runtime.process_file('next.pcd')
        self.assertEqual(len(self.loads),2)


@unittest.skipUnless(torch.cuda.is_available(),'CUDA unavailable')
class CudaPlaneCountTests(unittest.TestCase):
    def test_large_coordinates_and_threshold_boundaries_match_exact_cpu_counts(self):
        rng=np.random.default_rng(42)
        xyz=rng.uniform((-1e6,-2e6,-300),(1e6,2e6,500),(10003,3))
        xyz[:6,2]=[140.,-140.,np.nextafter(140.,0.),np.nextafter(-140.,0.),0.,141.]
        planes=np.array([[0.,0.,1.,0.],[.3,-.4,.5,100.],[1.,0.,0.,-999999.]])
        expected=np.array([np.count_nonzero(np.abs(xyz[:,0]*p[0]+xyz[:,1]*p[1]+xyz[:,2]*p[2]+p[3])<140.) for p in planes])
        np.testing.assert_array_equal(plane_support_counts_cuda(xyz,planes,140.),expected)

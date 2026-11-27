import os
os.environ['QT_QPA_PLATFORM'] = 'windows'
import json
import time
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
import numpy as np
from PySide6.QtCore import Qt
from PySide6.QtWidgets import QApplication
from vtkmodules.util.numpy_support import vtk_to_numpy
from ui.radar_workspace import RadarWorkspace
from ui.radar_result_panel import RadarResultPanel
from controllers.flow_controller import FlowController


class RadarWorkspaceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        preload = patch.object(RadarWorkspace, 'prepare_model', lambda self: None)
        preload.start(); self.addCleanup(preload.stop)
        self.workspace = RadarWorkspace()
        self.workspace.setAttribute(Qt.WidgetAttribute.WA_DontShowOnScreen, True)
        self.workspace.resize(950, 650); self.workspace.show()
        self.folder = TemporaryDirectory()

    def wait_for(self, predicate, timeout=8):
        start=time.monotonic()
        while not predicate() and time.monotonic()-start < timeout:
            self.app.processEvents(); time.sleep(.01)
        self.assertTrue(predicate())

    def tearDown(self):
        self.wait_for(lambda: not self.workspace.has_running_threads())
        self.workspace.close(); self.workspace.deleteLater(); self.app.processEvents()
        self.folder.cleanup()

    def test_every_source_point_and_label_reaches_the_three_d_renderer(self):
        self.assertFalse(self.workspace.view.testAttribute(Qt.WidgetAttribute.WA_NativeWindow))
        xyz = np.random.default_rng(91).normal(size=(101, 3)) + [1e6, -2e6, 500.]
        labels = np.arange(len(xyz)) % 5
        self.workspace.view.set_cloud(xyz, labels)
        self.assertEqual(self.workspace.view.point_count, len(xyz))
        for label, actor in self.workspace.view.actors.items():
            local = vtk_to_numpy(actor.GetMapper().GetInput().GetPoints().GetData())
            np.testing.assert_allclose(local + self.workspace.view.origin, xyz[labels == label], atol=1e-9, rtol=0)
        before=self.workspace.view.renderer.GetActiveCamera().GetPosition()
        self.workspace.view.set_view('顶视')
        self.assertNotEqual(before, self.workspace.view.renderer.GetActiveCamera().GetPosition())
        self.workspace.view.set_label_visible(4,False)
        self.assertFalse(self.workspace.view.actors[4].GetVisibility())

    def test_explicit_process_button_runs_in_background_and_loads_colored_output(self):
        txt = Path(self.folder.name)/'result.txt'
        xyz=np.arange(60,dtype=float).reshape(-1,3)
        np.savetxt(txt,np.c_[xyz,np.arange(len(xyz))%5])
        called=[]; outputs=[]; progress=[]
        class Service:
            def __init__(self,progress_callback): self.progress=progress_callback
            def process_file(self,path,result_tag):
                called.append(path); self.progress(30,'模型处理中'); time.sleep(.15)
                return dict(success=True,message='完成',pcd_path=path,segmented_cloud_path=str(txt),boards=[],extra_output={'kept':True})
        self.workspace._input_path=str(Path(self.folder.name)/'input.pcd')
        self.workspace.run_button.setEnabled(True)
        self.workspace.result_ready.connect(outputs.append)
        self.workspace.status_changed.connect(progress.append)
        class Runtime:
            def process_file(self,path,progress,result_tag):
                return Service(progress).process_file(path,result_tag)
        with patch('services.radar_runtime.get_radar_runtime',return_value=Runtime()):
            self.assertFalse(called)
            self.workspace.run_button.click()
            self.assertTrue(self.workspace.processing)
            self.assertFalse(self.workspace.run_button.isEnabled())
            self.wait_for(lambda: bool(outputs) and self.workspace._segmented is not None)
        self.assertEqual(len(called),1)
        self.assertIn('模型处理中',progress)
        self.assertTrue(outputs[0]['extra_output']['kept'])
        self.assertEqual(self.workspace.view.point_count,len(xyz))

    def test_algorithm_error_is_visible_and_the_run_button_recovers(self):
        class Service:
            def __init__(self,progress_callback): pass
            def process_file(self,*args,**kwargs): raise RuntimeError('测试模型读取失败')
        outputs=[]; self.workspace.result_ready.connect(outputs.append)
        self.workspace._input_path='test.pcd'
        class Runtime:
            def process_file(self,path,progress,result_tag):
                return Service(progress).process_file(path,result_tag)
        with patch('services.radar_runtime.get_radar_runtime',return_value=Runtime()):
            self.workspace.start_processing(); self.wait_for(lambda: bool(outputs))
        self.assertFalse(outputs[0]['success'])
        self.assertIn('测试模型读取失败',outputs[0]['message'])
        self.assertTrue(self.workspace.run_button.isEnabled())

    def test_selecting_pcd_never_reads_or_renders_the_raw_cloud(self):
        with patch.object(self.workspace, '_load_cloud') as load:
            self.workspace.set_input_path('selected_vehicle.pcd')
        load.assert_not_called()
        self.assertIsNone(self.workspace._segmented)
        self.assertEqual(self.workspace.view.point_count,0)
        self.assertFalse(hasattr(self.workspace,'cloud_mode'))
        self.assertTrue(self.workspace.waiting.isVisible())

    def test_result_cards_and_full_output_preserve_dimensions_corners_and_diagnostics(self):
        panel=RadarResultPanel()
        result=dict(success=True,boards=[dict(board_label='label_2',length_mm=10000,width_mm=2500,height_mean_mm=1200)],
                    corner_ids=['P1'],world_points={'P1':dict(x=1,y=2,z=3)},
                    stage_counts={'original':5189041},algorithm_output={'extra_measurement':{'value':73}})
        panel.set_result(result)
        self.assertIn('10000',panel.metrics.item(0,1).text())
        self.assertEqual(panel.corners.item(0,3).text(),'3')
        self.assertEqual(panel.tree.topLevelItemCount(),len(result))
        node=next(panel.tree.topLevelItem(i) for i in range(panel.tree.topLevelItemCount()) if panel.tree.topLevelItem(i).text(0)=='algorithm_output')
        panel._expand_tree(node)
        self.assertEqual(node.child(0).text(0),'extra_measurement')
        panel.close()

    def test_flow_normalization_does_not_drop_any_radar_outputs(self):
        controller=FlowController.__new__(FlowController)
        result=dict(success=True,coordinate_frame='world',corner_ids=['P1','P2','P3','P4'],
                    world_points={f'P{i}':dict(x=i,y=2,z=3) for i in range(1,5)},
                    boards=[{'length_mm':12000}],has_front_board=True,has_temporary_support=False,
                    stage_counts={'original':5000000},timing={'total_s':36.},segmented_cloud_path='full.txt',
                    algorithm_output={'diagnostic':'preserved'})
        normalized=controller._normalize_radar_result(result)
        for key in ('boards','has_front_board','has_temporary_support','stage_counts','timing','segmented_cloud_path','algorithm_output'):
            self.assertEqual(normalized[key],result[key])


if __name__=='__main__': unittest.main()

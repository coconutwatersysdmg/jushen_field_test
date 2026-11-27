"""Physical front/near corner order must survive small yaw about the PCA tie."""
from dataclasses import replace
import numpy as np
from algorithm_modules.point_cloud_segment_module import point_cloud_pipeline as p


def test_single_board_numbering_and_dimensions_are_fixed_across_yaw():
    config=replace(p.PipelineConfig(),edge_plane_iterations=45,line_ransac_iterations=100)
    width,length=np.meshgrid(np.linspace(3000,5500,101),np.linspace(-5000,8000,241))
    base=np.c_[width.ravel(),length.ravel()]
    for degrees in (-3.,-.5,.5,3.):
        theta=np.deg2rad(degrees);rotation=np.array([[np.cos(theta),-np.sin(theta)],[np.sin(theta),np.cos(theta)]])
        xy=(base-[4250,1500])@rotation.T+[4250,1500]
        xyz=np.c_[xy,np.full(len(xy),1350.)]
        result=p.process_segmented_points_timed(xyz,np.full(len(xyz),2),config)[0]
        board=result['label_2'];assert board is not None
        corners=np.asarray(board['global_plane_radar_corners_xyz_mm'])
        unrotated=(corners[:,:2]-[4250,1500])@rotation+[4250,1500]
        # Physical P1/P2 are front near/far; P3/P4 are rear near/far.
        np.testing.assert_allclose(unrotated,[[3000,8000],[5500,8000],[3000,-5000],[5500,-5000]],atol=10)
        assert abs(board['length_mm']-13000)<15
        assert abs(board['width_mm']-2500)<15
        height=board['height_estimation']
        assert height['crop_start']=='this_deck_head'
        assert height['crop_start_corner_ids']==['P1','P2']

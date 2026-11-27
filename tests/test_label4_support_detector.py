import unittest
import numpy as np
from algorithm_modules.point_cloud_segment_module.attribute_detectors.support_detector import detect_support


def grid_surface(u, v, z):
    a,b=np.meshgrid(u,v)
    return np.c_[a.ravel(),b.ravel(),np.broadcast_to(z,a.shape).ravel()]


def fixture(kind='step'):
    width=np.linspace(-1400,1400,73)
    high=grid_surface(np.linspace(-4000,-40,81),width[::2],1000.)
    low=grid_surface(np.linspace(40,6000,120),width[::2],600.)
    v,h=np.meshgrid(width,np.linspace(600,1000,17))
    joint=np.c_[np.zeros(v.size),v.ravel(),h.ravel()]
    if kind=='lean':
        joint[:,0]=(joint[:,2]-600)*.1
    if kind=='parallel':
        joint=np.vstack([joint,joint+[200,0,0]])
    if kind in ('block','small_block'):
        depth,width_range,height=(300,(-400,400),(600,1000)) if kind=='block' else (200,(700,1000),(650,950))
        vv,hh=np.meshgrid(np.linspace(*width_range,21),np.linspace(*height,15))
        front=np.c_[np.full(vv.size,depth),vv.ravel(),hh.ravel()]
        uu,vv=np.meshgrid(np.linspace(0,depth,13),np.linspace(*width_range,21))
        top=np.c_[uu.ravel(),vv.ravel(),np.full(uu.size,height[1])]
        uu,hh=np.meshgrid(np.linspace(0,depth,13),np.linspace(*height,15))
        side=np.c_[uu.ravel(),np.full(uu.size,width_range[0]),hh.ravel()]
        joint=np.vstack([joint,front,top,side])
    if kind=='rim':
        rim=grid_surface(np.linspace(-250,-20,10),np.linspace(-1400,1400,15),960.)
        joint=np.vstack([joint,rim])
    xyz=np.vstack([high,low,joint])
    labels=np.r_[np.full(len(high),2),np.full(len(low),3),np.full(len(joint),4)]
    return xyz,labels


class SupportTests(unittest.TestCase):
    def test_plain_vertical_step_has_no_temporary_support(self):
        self.assertEqual(detect_support(*fixture())['category'],'absent')

    def test_multiple_block_surfaces_are_support(self):
        self.assertEqual(detect_support(*fixture('block'))['category'],'present')

    def test_parallel_surfaces_do_not_escape_as_concentrated_normals(self):
        result=detect_support(*fixture('parallel'))
        self.assertGreater(result['features']['middle_normals']['concentration'],.9)
        self.assertEqual(result['category'],'present')

    def test_small_local_block_is_not_diluted_by_large_step(self):
        self.assertEqual(detect_support(*fixture('small_block'))['category'],'present')

    def test_slightly_tilted_step_is_still_absent(self):
        self.assertEqual(detect_support(*fixture('lean'))['category'],'absent')

    def test_small_upper_rim_is_not_a_temporary_object(self):
        self.assertEqual(detect_support(*fixture('rim'))['category'],'absent')

    def test_rotation_translation_and_ground_tilt_are_supported(self):
        xyz,labels=fixture('block')
        yaw,pitch=np.deg2rad(68),np.deg2rad(4)
        rz=np.array([[np.cos(yaw),-np.sin(yaw),0],[np.sin(yaw),np.cos(yaw),0],[0,0,1]])
        ry=np.array([[np.cos(pitch),0,np.sin(pitch)],[0,1,0],[-np.sin(pitch),0,np.cos(pitch)]])
        self.assertEqual(detect_support(xyz@(rz@ry).T+[1e6,-2e6,3e6],labels)['category'],'present')

    def test_single_deck_is_not_applicable(self):
        xyz,labels=fixture()
        labels[labels==3]=2
        labels[labels==4]=0
        self.assertEqual(detect_support(xyz,labels)['category'],'not_applicable')

    def test_missing_joint_requires_review(self):
        xyz,labels=fixture()
        labels[labels==4]=0
        self.assertEqual(detect_support(xyz,labels)['category'],'review')

    def test_invalid_labels_are_rejected(self):
        xyz,labels=fixture()
        labels[0]=7
        with self.assertRaises(ValueError):detect_support(xyz,labels)


if __name__=='__main__':unittest.main()

import numpy as np
from algorithm_modules.point_cloud_segment_module.attribute_detectors.front_board_detector import classify_front_board
from tests.test_front_board_detector import scene


def test_absent_or_few_label1_points_are_no_front_board():
    xyz,labels=scene('tall');floor=xyz[labels==2];red=xyz[labels==1]
    for count in (0,1,2,19):
        points=np.vstack([floor,red[:count]])
        classes=np.r_[np.full(len(floor),2),np.ones(count)]
        before=points.copy();before_labels=classes.copy()
        result=classify_front_board(points,classes)
        assert result['category']=='none' and result['has_front_board'] is False
        assert result['requires_review'] is False
        np.testing.assert_array_equal(points,before);np.testing.assert_array_equal(classes,before_labels)


def test_detached_cab_only_leaves_no_front_edge_candidate():
    xyz,labels=scene('tall',cab=True)
    keep=(labels==2)|(xyz[:,1]<-1500)
    result=classify_front_board(xyz[keep],labels[keep])
    assert result['has_front_board'] is False and result['requires_review'] is False

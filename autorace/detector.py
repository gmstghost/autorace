import numpy as np
import logging

from autorace import tracker as tr


logging.basicConfig(level=logging.INFO, format="[%(levelname)s %(lineno)d] %(message)s")


MIN_DETECT_AREA = 100
CURRENT_LINE_POS = 1.3


# calculate theta
def _get_theta(pos1, pos2): 
    dx = pos1[0] - pos2[0]
    dy = pos1[1] - pos2[1]

    if dy == 0:
        return 0    
    
    return -np.degrees(np.arctan(dx/dy))


# calculate target point
def _cal_target_point(left_center, right_center, lane_width):
    if left_center is not None and right_center is not None:        # both lane
        return int((left_center[0] + right_center[0]) / 2), int((left_center[1] + right_center[1]) / 2)
    
    elif left_center is not None:                                   # left
        return left_center[0] + int(lane_width / 2), left_center[1]
    
    elif right_center is not None:                                  # right
        return right_center[0] - int(lane_width / 2), right_center[1]
    
    return None         # no lane


def lane_detect(yellow_mask, white_mask, cur_pos, lane_width=300):
    # yellow (left)
    yellow_hulls = tr.extract_lane_contours(yellow_mask, min_length=50, min_aspect_ratio=2.0)
    if not yellow_hulls:
        return None
 
    left_hull = yellow_hulls[0]                         # longest yellow contour
    left_center = tr.get_lookahead_point(left_hull)
 
    # white (right)
    right_hull, right_center = None, None
    for hull in tr.extract_lane_contours(white_mask, min_length=50, min_aspect_ratio=2.0):
        center = tr.get_lookahead_point(hull)
        if center[0] > left_center[0]:
            right_hull, right_center = hull, center
            break
 
    target_pt = _cal_target_point(left_center, right_center, lane_width)
    theta = _get_theta(cur_pos, target_pt)
 
    return {
        "theta": theta,
        "target_point": target_pt,
        "mode": "both" if right_center is not None else "yellow_only",
        "left_hull": left_hull,
        "right_hull": right_hull,
        "left_center": left_center,
        "right_center": right_center
    }
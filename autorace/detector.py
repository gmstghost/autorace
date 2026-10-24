import numpy as np
import logging

from autorace import tracker as tr
import params as pr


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


def _sep_hulls(valid_hulls, cam_w):
    left_hull, right_hull = None, None
    
    if len(valid_hulls) == 2:           # two hulls
        x0 = valid_hulls[0][0][0][0]
        x1 = valid_hulls[1][0][0][0]
        if x0 < x1:
            left_hull, right_hull = valid_hulls[0], valid_hulls[1]
        else:
            left_hull, right_hull = valid_hulls[1], valid_hulls[0]

    elif len(valid_hulls) == 1:         # one hull
        x0 = valid_hulls[0][0][0][0]
        if x0 < (cam_w / 2):
            left_hull = valid_hulls[0]
        else:
            right_hull = valid_hulls[0]
            
    return left_hull, right_hull


# calculate target point
def _cal_target_point(left_center, right_center, lane_width):
    if left_center is not None and right_center is not None:        # both lane
        return int((left_center[0] + right_center[0]) / 2), int((left_center[1] + right_center[1]) / 2)
    
    elif left_center is not None:                                   # left
        return left_center[0] + int(lane_width / 2), left_center[1]
    
    elif right_center is not None:                                  # right
        return right_center[0] - int(lane_width / 2), right_center[1]
    
    return None         # no lane


def lane_detect(mask, cam_w, cam_h, line_num, lane_width=300):  
    if line_num == 2:  
        lane_hulls = tr.extract_lane_contours(mask, min_length=50, min_aspect_ratio=2.0)
        cur_pos = (cam_w/2, cam_h)

        left_hull, right_hull = _sep_hulls(lane_hulls[:2], cam_w)               # keep two largest hulls

        # find closest hull
        left_center = tr.get_lookahead_point(left_hull) if left_hull is not None else None
        right_center = tr.get_lookahead_point(right_hull) if right_hull is not None else None


        target_pt = _cal_target_point(left_center, right_center, lane_width)    

        if target_pt is None:
            return None

        theta = _get_theta(cur_pos, target_pt)

        return {
            "theta": theta,
            "target_point": target_pt,
            "left_hull": left_hull,
            "right_hull": right_hull,
            "left_center": left_center,
            "right_center": right_center
        }

    elif line_num == 1:
        line_hulls = tr.extract_approxPolyDP(mask, min_area=MIN_DETECT_AREA)
        line_hulls = tr.sort_contour_area(line_hulls)
        if len(line_hulls) > 0:
            line_hull = line_hulls[0]
        else:
            return None
        line_pos = tr.sel_contour_distance_point(line_hull, (cam_w/2, cam_h*CURRENT_LINE_POS), 2)

        return{
            "target_point": line_pos,
            "line_hull": line_hull,
        }


def object_detect(object_mask, cam_w, min_w, min_h):
    object_rects = tr.extract_rects(object_mask, min_w=min_w, min_h=min_h)
    object_rects = tr.sel_contour_distance_point(object_rects, (cam_w / 2, None))
    
    if not object_rects:
        return None

    return {
        "target_rect": object_rects[0],
        "all_rects": object_rects
    }


def stair_detect(stair_mask, cam_w, min_area):    
    stair_rects = tr.extract_rects(stair_mask, min_w=0, min_h=0)                        # get all boxes, no size limit
    valid_rects = [rect for rect in stair_rects if (rect[2] * rect[3]) >= min_area]     # keep boxes with area big enough

    if not valid_rects:         # no box left
        return None
    
    valid_rects = tr.sort_rect_distance_point(valid_rects, (cam_w / 2, None))           # sort by distance, (closest)
    
    return valid_rects[0]
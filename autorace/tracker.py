import logging
import numpy as np
import cv2

# detect rectangle center
def rect_center(rect):
    x, y, w, h = rect
    return (x + w/2, y + h/2)


# euclidean distance
def distance(pos1, pos2):
    x_valid = pos1[0] is not None and pos2[0] is not None
    y_valid = pos1[1] is not None and pos2[1] is not None

    if x_valid and y_valid:
        return ((pos1[0] - pos2[0])**2 + (pos1[1] - pos2[1])**2) ** 0.5
    
    if x_valid: return abs(pos1[0] - pos2[0])
    if y_valid: return abs(pos1[1] - pos2[1])
    
    return None


# get target point
def get_lookahead_point(contour):  
    pts = contour[:, 0, :]
    top_pts = pts[pts[:, 1].argsort()][:max(1, len(pts) // 20)]
    return tuple(top_pts.mean(axis=0).astype(int))


# check contour validity
def _is_valid(c, min_length, min_aspect_ratio):  
    if cv2.arcLength(c, closed=False) < min_length: return False                
    w, h = cv2.minAreaRect(c)[1]                                                
    return min(w, h) > 0 and max(w, h) / min(w, h) >= min_aspect_ratio          


# find lane contours
def extract_lane_contours(mask, min_length=50, min_aspect_ratio=2.0):  
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)            
    valid_contours = [c for c in contours if _is_valid(c, min_length, min_aspect_ratio)]
    return sorted(valid_contours, key=lambda c: cv2.arcLength(c, False), reverse=True)


# contour extract functions
def _extract_contours(mask, min_area=0):
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    return [c for c in contours if cv2.contourArea(c) >= min_area]


def extract_convexHulls(mask, min_area=0):
    contours = _extract_contours(mask, min_area)
    hulls = map(lambda c: cv2.convexHull(c, clockwise=True), contours)
    return list(hulls)


def extract_approxPolyDP(mask, epsilon=0.01, min_area=0):
    contours = _extract_contours(mask, min_area)
    polyDPs = map(lambda c: cv2.approxPolyDP(c, epsilon*cv2.arcLength(c, True), True), contours)
    return list(polyDPs)


# contour sort function
def sort_contour_area(contours):
    return sorted(contours, key=cv2.contourArea, reverse=True)


#contour select function
def sel_contour_distance_point(contour, target_pos, num=1):
    sorted_pts = sorted(contour[:, 0, :], key=lambda p: distance(p, target_pos), reverse=True)
    return tuple(map(int, np.average(sorted_pts[:num], axis=0)))

# center select func
def _sel_rect_center(rect):
    return tuple(map(int, rect_center(rect)))                   # return center as int tuple


# farthest corner func
def _sel_rect_distance_corner(rect, pos):
    x, y, w, h = rect                                           # unpack rect coordinates
    px, py = pos                                                # unpack target position
    
    if px is None and py is None:                               # if pos is invalid
        logging.error("SortError: Cannot calculate distance")   # log error message
        return None
        
    cx = max((x, x+w), key=lambda p: abs(px-p)) if px is not None else x + w//2     # calc farthest X
    cy = max((y, y+h), key=lambda p: abs(py-p)) if py is not None else y + h//2     # calc farthest Y
    return (cx, cy)                                                                 # return corner tuple


# rect extract func
def extract_rects(mask, min_area=0, min_w=0, min_h=0):                              # define rect extract func
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)    # find external contours
    valid_cnts = [c for c in cnts if cv2.contourArea(c) >= min_area]                # filter contours by area
    rects = [cv2.boundingRect(c) for c in valid_cnts]                               # convert to bounding boxes
    return [r for r in rects if r[2] >= min_w and r[3] >= min_h]                    # filter by width and height


# sort by point func
def sort_rect_distance_point(rects, pos):
    return sorted(rects, key=lambda r: distance(pos, rect_center(r)))               # sort by distance to pos


# sort by stack func
def sort_rect_distance_stack(rects, stack, weights=None):
    if not stack:                                             # if stack is empty
        return rects                                          # return original rects
    if weights is not None:                                   # if weights provided
        n = min(len(stack), len(weights))                     # find minimum length
        stack, weights = stack[-n:], weights[-n:]             # slice to match lengths

    # sort by weighted avg distance    
    return sorted(rects, key=lambda r: np.average([distance(rect_center(s), rect_center(r)) for s in stack], weights=weights))


# sort by size func
def sort_rect_size(rects):
    return sorted(rects, key=lambda r: r[2] * r[3], reverse=True)   # sort by area descending


# weighted point
def sel_rect_average_point_power(rect, pos, max_size, power=2):
    corner_pos = _sel_rect_distance_corner(rect, pos)               # get farthest corner
    if not corner_pos:                                              # if corner is invalid
        return None
        
    cx, cy = _sel_rect_center(rect)                                 # get rect center
    dx, dy = corner_pos                                             # unpack corner coords
    px, py = pos                                                    # unpack target pos
    mx, my = max_size                                               # unpack max size limit
    w, h = rect[2], rect[3]                                         # get rect width and height
    
    # calc weighted X, Y
    res_x = int(np.average([cx, dx], weights=[1-(w/mx)**power, (w/mx)**power])) if (px is not None and mx) else cx 
    res_y = int(np.average([cy, dy], weights=[1-(h/my)**power, (h/my)**power])) if (py is not None and my) else cy 
    
    return (res_x, res_y)                                       # return final point tuple


# point select functions
def sel_rect_center(rect):
    return tuple(map(int, rect_center(rect)))


# select farthest point
def sel_rect_distance_corner(rect, pos):
    x, y, w, h = rect

    x_valid = pos[0] is not None
    y_valid = pos[1] is not None
    if x_valid and y_valid:
        return max([(x, y), (x+w, y), (x, y+h), (x+w, y+h)], key=lambda p: distance(pos, p))
    if x_valid:
        return (max([x, x+w], key=lambda p: abs(pos[0]-p)), y+h//2)
    if y_valid:
        return (x+w//2, max([y, y+h], key=lambda p: abs(pos[1]-p)))
    logging.error("SortError: Cannot calculate distance")
    return None
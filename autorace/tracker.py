import numpy as np
import cv2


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
import cv2
import numpy as np
import logging

from autorace import tracker as tr


logging.basicConfig(level=logging.INFO, format="[%(levelname)s %(lineno)d] %(message)s")


MIN_DETECT_AREA = 100
CURRENT_LINE_POS = 1.3

MIN_SIGN_AREA = 400             # 이보다 작은 표지판은 화살표를 읽을 수 없음 (px^2)
MIN_SIGN_CIRCULARITY = 0.6      # 비스듬히 보여 타원이 된 표지판까지 허용
MIN_ARROW_RATIO = 0.05          # 표지판 면적 대비 화살표 면적 범위
MAX_ARROW_RATIO = 0.6
MIN_TAIL_OFFSET = 0.15          # 꼬리가 중앙에서 이 비율 이상 치우쳐야 방향 판단 (화살표 폭 기준)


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


# 섬 차선은 보지 않고 바깥 차선 하나만 따라간다 (left: 가장 왼쪽 노랑, right: 가장 오른쪽 흰색).
# 바깥 차선은 원호라서 가까워지면 minAreaRect가 정사각형에 가까워지므로 종횡비 조건은 끈다.
FORK_MIN_LENGTH = 100

def _select_fork_lanes(yellow_mask, white_mask, direction):
    mask = yellow_mask if direction == 'left' else white_mask
    hulls = tr.extract_lane_contours(mask, min_length=FORK_MIN_LENGTH, min_aspect_ratio=1.0)
    if not hulls:
        return (None, None), (None, None)

    lanes = [(hull, tr.get_lookahead_point(hull)) for hull in hulls]
    if direction == 'left':
        return min(lanes, key=lambda lane: lane[1][0]), (None, None)
    return (None, None), max(lanes, key=lambda lane: lane[1][0])


# direction: None이면 일반 주행, 'left'/'right'면 해당 갈림길 차선을 선택
def lane_detect(yellow_mask, white_mask, cur_pos, lane_width=300, direction=None):
    if direction in ('left', 'right'):
        (left_hull, left_center), (right_hull, right_center) = _select_fork_lanes(yellow_mask, white_mask, direction)

        # bounding box
        l_bdbox = cv2.boxPoints(cv2.minAreaRect(left_hull))
        l_bdbox = np.intp(l_bdbox)
        
        if left_center is None and right_center is None:
            return None
    else:
        # yellow (left)
        yellow_hulls = tr.extract_lane_contours(yellow_mask, min_length=50, min_aspect_ratio=2.0)
        if not yellow_hulls:
            return None

        left_hull = yellow_hulls[0]                         # longest yellow contour 
        left_center = tr.get_lookahead_point(left_hull)

        # bounding box
        l_bdbox = cv2.boxPoints(cv2.minAreaRect(left_hull))
        l_bdbox = np.intp(l_bdbox)

        # white (right)
        right_hull, right_center = None, None
        for hull in tr.extract_lane_contours(white_mask, min_length=50, min_aspect_ratio=2.0):
            center = tr.get_lookahead_point(hull)
            if center[0] > left_center[0]:
                right_hull, right_center = hull, center
                break

    target_pt = _cal_target_point(left_center, right_center, lane_width)
    theta = _get_theta(cur_pos, target_pt)

    if left_center is not None and right_center is not None:
        mode = "both"
    else:
        mode = "yellow_only" if left_center is not None else "white_only"

    return {
        "theta": theta,
        "target_point": target_pt,
        "mode": mode,
        "left_hull": left_hull,
        "right_hull": right_hull,
        "left_center": left_center,
        "right_center": right_center,
        "left_bounding": l_bdbox
    }


# 좌/우회전 화살표는 꼬리가 아래로 뻗어 있고 머리는 꼬리 반대쪽을 향한다.
# 화살표 아래쪽 1/4(꼬리)의 좌우 위치로 방향을 판단한다.
def _read_arrow(holes, sign_area):
    if not holes:
        return {"reason": "no hole"}

    arrow = max(holes, key=cv2.contourArea)
    ratio = cv2.contourArea(arrow) / sign_area
    if not MIN_ARROW_RATIO <= ratio <= MAX_ARROW_RATIO:
        return {"arrow": arrow, "ratio": ratio, "reason": "bad hole size"}

    x, y, w, h = cv2.boundingRect(arrow)
    filled = np.zeros((h, w), dtype=np.uint8)
    cv2.drawContours(filled, [arrow], -1, 255, -1, offset=(-x, -y))

    tail_columns = np.nonzero(filled[-max(1, h // 4):])[1]
    tail_offset = (tail_columns.mean() - (w - 1) / 2) / w

    result = {"arrow": arrow, "ratio": ratio, "tail_offset": tail_offset}
    if abs(tail_offset) < MIN_TAIL_OFFSET:
        result["reason"] = "tail centered"
    else:
        result["direction"] = 'left' if tail_offset > 0 else 'right'
    return result


# 파란 물체마다 판단에 쓰인 값과 거부 사유를 돌려준다.
# RETR_CCOMP는 얇은 바깥 테두리 안에 있는 파란 원도 최상위로 찾아준다.
def inspect_blue_objects(blue_mask, min_area=MIN_SIGN_AREA):
    objects = []
    contours, hierarchy = cv2.findContours(blue_mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    if hierarchy is None:
        return objects

    for i, contour in enumerate(contours):
        if hierarchy[0][i][3] != -1:        # 구멍은 건너뜀
            continue

        area = cv2.contourArea(contour)
        perimeter = cv2.arcLength(contour, closed=True)
        circularity = 4 * np.pi * area / perimeter ** 2 if perimeter > 0 else 0.0
        obj = {
            "contour": contour, "bbox": cv2.boundingRect(contour), "area": area, "circularity": circularity,
            "arrow": None, "ratio": None, "tail_offset": None, "direction": None, "reason": None,
        }

        if area < min_area:
            obj["reason"] = "too small"
        elif circularity < MIN_SIGN_CIRCULARITY:
            obj["reason"] = "not round"
        else:
            holes = [c for c, node in zip(contours, hierarchy[0]) if node[3] == i]
            obj.update(_read_arrow(holes, area))

        objects.append(obj)

    return objects


# 파란 원 안의 구멍을 화살표로 보고 방향을 읽는다. 화살표가 없는 파란 물체는 제외된다.
def detect_arrow_signs(blue_mask, min_area=MIN_SIGN_AREA):
    return [{"direction": obj["direction"], "bbox": obj["bbox"]}
            for obj in inspect_blue_objects(blue_mask, min_area) if obj["direction"] is not None]

import cv2
import numpy as np

FONT = cv2.FONT_HERSHEY_SIMPLEX
# BGR
WHITE   = (255, 255, 255)
RED     = (0, 0, 255)
GREEN   = (0, 255, 0)
YELLOW  = (0, 255, 255)
CYAN    = (255, 255, 0)
MAGENTA = (255, 0, 255)


def overlay_masks(img, pairs, alpha=0.5):
    """pairs: [(mask, bgr), ...]  마스크 픽셀에만 틴트 (in-place, 복사 없음)"""
    for mask, color in pairs:
        m = mask > 0
        if m.any():
            img[m] = (img[m] * (1 - alpha) + np.array(color, np.float32) * alpha).astype(np.uint8)
    return img


def draw_marker(img, pt, color, r=4):
    """검은 테두리가 있는 점: 어떤 배경에서도 잘 보임"""
    p = (int(pt[0]), int(pt[1]))
    cv2.circle(img, p, r + 2, (0, 0, 0), -1)
    cv2.circle(img, p, r, color, -1)


def draw_hud(img, lines, x=8, y=8, line_h=20, width=200):
    """lines: [(text, bgr), ...] / 영문·숫자만 사용"""
    h = line_h * len(lines) + 8
    img[y:y+h, x:x+width] = (img[y:y+h, x:x+width] * 0.4).astype(np.uint8)  # HUD 영역만 어둡게
    for i, (text, color) in enumerate(lines):
        cv2.putText(img, text, (x + 6, y + 18 + i * line_h), FONT, 0.5, color, 1, cv2.LINE_AA)


def tile(images, labels, cell=(320, 240), cols=2):
    """여러 이미지를 격자 한 장으로 (보기 모드 2일 때만 호출)"""
    cells = []
    for img, label in zip(images, labels):
        interp = cv2.INTER_NEAREST if img.ndim == 2 else cv2.INTER_AREA
        c = cv2.resize(img, cell, interpolation=interp)      # 먼저 줄이고
        if c.ndim == 2:
            c = cv2.cvtColor(c, cv2.COLOR_GRAY2BGR)          # 나중에 변환 (더 쌈)
        cv2.putText(c, label, (6, 18), FONT, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(c, label, (6, 18), FONT, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
        cells.append(c)
    while len(cells) % cols:
        cells.append(np.zeros_like(cells[0]))
    return np.vstack([np.hstack(cells[i:i+cols]) for i in range(0, len(cells), cols)])
import numpy as np

# =============  lane  =============

MIN_WHI_LINE = np.array([0, 0, 193])
MAX_WHI_LINE = np.array([173, 33, 255])

MIN_YEL_LINE = np.array([24, 64, 163])
MAX_YEL_LINE = np.array([41, 255, 255])

# =============  traffic light  =============

MIN_RED_HSV = np.array([0, 186, 176])
MAX_RED_HSV = np.array([8, 255, 224])

MIN_GRE_HSV = np.array([47, 129, 190])
MAX_GRE_HSV = np.array([62, 204, 246])

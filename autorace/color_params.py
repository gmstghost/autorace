import numpy as np

# =============  lane  =============

MIN_WHI_LINE = np.array([0, 0, 193])
MAX_WHI_LINE = np.array([173, 50, 255])

MIN_YEL_LINE = np.array([24, 64, 163])
MAX_YEL_LINE = np.array([41, 255, 255])

# =============  traffic light  =============

MIN_RED_HSV = np.array([0, 186, 176])
MAX_RED_HSV = np.array([179, 255, 230])

MIN_GRE_HSV = np.array([47, 90, 190])
MAX_GRE_HSV = np.array([64, 204, 255])

# =============  intersection sign  =============

MIN_BLU_SIGN = np.array([105, 228, 64])
MAX_BLU_SIGN = np.array([116, 255, 233])

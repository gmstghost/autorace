import numpy as np

# =============  lane  =============

MIN_WHI_LINE = np.array([0, 0, 183])
MAX_WHI_LINE = np.array([173, 19, 255])

MIN_YEL_LINE = np.array([26, 141, 204])
MAX_YEL_LINE = np.array([33, 255, 255])


# =============  traffic light  =============

MIN_RED_HSV = np.array([0, 232, 183])
MAX_RED_HSV = np.array([179, 255, 224])

MIN_GRE_HSV = np.array([50, 73, 186])
MAX_GRE_HSV = np.array([68, 169, 235])
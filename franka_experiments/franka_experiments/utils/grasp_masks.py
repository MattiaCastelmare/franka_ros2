"""Object contour transport, including holes occupied by the hand or background."""
import cv2


def contours_with_holes(mask, min_area_ratio=0.15):
    contours, hierarchy = cv2.findContours(mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    if hierarchy is None:
        return []
    parents = hierarchy[0, :, 3]
    largest = max(cv2.contourArea(c) for i, c in enumerate(contours) if parents[i] < 0)
    roots = {i for i, c in enumerate(contours)
             if parents[i] < 0 and cv2.contourArea(c) >= min_area_ratio * largest}
    # fillPoly applies the even-odd rule to the whole list, reconstructing the holes.
    return [c.reshape(-1, 2) for i, c in enumerate(contours) if i in roots or parents[i] in roots]

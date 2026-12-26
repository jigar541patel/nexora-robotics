"""RGB color segmentation for the warehouse's amber obstacles."""
import cv2
import numpy as np


def annotate(rgb):
    image = rgb.copy()
    mask = cv2.inRange(cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV),
                       (4, 65, 35), (28, 255, 255))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 7), np.uint8))
    boxes = []
    for contour in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        x, y, w, h = cv2.boundingRect(contour)
        if w*h < rgb.shape[0]*rgb.shape[1]*.003 or min(w,h)<5:
            continue
        boxes.append((x,y,w,h))
        cv2.rectangle(image, (x,y), (x+w-1,y+h-1), (72,255,186), 2)
        cv2.putText(image, 'amber', (x,max(12,y-4)), 0, .4, (72,255,186), 1)
    return image, boxes

import numpy as np
import cv2 as cv

cap = cv.VideoCapture()
if not cap.isOpened():
    print("Cannot open Camera")
    exit()

while Ture:
    ret,frame = cap.read()
    if not ret:
        print("Can't receive frame(stream end?).Exiting...")
        break
    gray = cv.cvtColor(frame,cv.COLOR_BGR2GRAY)
    cv.imshow("frame",gray)
    if cv.waitKey(1) == ord("q"):
        break
cap.release()
cv.destroyAllWindows()
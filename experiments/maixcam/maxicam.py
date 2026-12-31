import cv2
import numpy as np

img = cv2.imread('paper.jpg')
gary_img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
img1 = cv2.equalizeHist(gary_img)
cv2.imshow('img', img)
# cv2.imshow('gary_img',gary_img)
# #cv2.imshow('img1',img1)
# guss_img=cv2.GaussianBlur(img,(5,5),0)
# cv2.imshow('guss_img',guss_img)
# mid_img=cv2.medianBlur(img,5)
# cv2.imshow('mid_img',mid_img)
thresh = cv2.adaptiveThreshold(gary_img, 255, cv2.ADAPTIVE_THRESH_MEAN_C, cv2.THRESH_BINARY, 11, 2)
# guss_thresh=cv2.medianBlur(thresh,5)
cv2.imshow('thresh', thresh)

contours, hierarchy = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
edged = img.copy()
cv2.drawContours(edged, contours, -1, (0, 255, 0), 2)
cv2.imshow('edged', edged)

cv2.waitKey(0)
cv2.destroyAllWindows()

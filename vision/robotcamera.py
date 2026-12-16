# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from time import sleep
import numpy as np
import re
import scipy
import cv2
import math

import config
from robot_logging import get_logger
from vision.pipeline import capture_line_follow_gray

logger = get_logger("vision/robotcamera")


class CameraUnavailableError(RuntimeError):
    pass


def camera_available(picam2):
    return picam2 is not None



def _ring_camera():
    """The robosense daemon's frame ring, shaped like the Picamera2 calls vision/pipeline.py makes."""
    import robosense_py  # type: ignore  # built from robosense/, not a requirements.txt package

    cam = robosense_py.RingCamera()
    cam.capture_request().release()  # fail here, not in the capture loop, if no frames arrive
    logger.info("camera: robosense frame ring")
    return cam


def roboCamInit():
    try:
        return _ring_camera()
    except Exception as err:
        logger.error("camera init unavailable (robosense frame ring): %s", err)
        return None


#sin A = Opp/Hyp
#cos A = Adj/Hyp
#tan A = Opp/Adj
#Ang = arccot(adj/opp)
#Ang = arctan(opp/ajd)
#Ang = arccos(adj/hyp)
#Ang = arcsin(opp/hyp)
def findLine(picam2):
    angle = 0
    distance = 0
    image = picam2.capture_array()
    #tmp, image = picam2.read()
    imageHSV = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    #image = cv2.cvtColor(image, cv2.COLOR_RGB2HSV)
    #imageHSV = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    #image = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)
    
    line = cv2.inRange(imageHSV, (100,50,50), (140,255,255))
    kernel = np.ones((3,3), np.uint8)
    line = cv2.erode(line, kernel, iterations=20)
    line = cv2.dilate(line, kernel, iterations=5)
    contours, hierarchy = cv2.findContours(line,cv2.RETR_TREE,cv2.CHAIN_APPROX_SIMPLE)
    
    
    #eventually, sort the rectangles, and only follow the biggest one
    #assuming we have 1 contour for now
    if (len(contours) > 0):
        cnt = contours[0]
        cv2.drawContours(imageHSV, [cnt], 0, (0,255,0), 3)
        #find the minimum area rectangle
        #rect = cv2.minAreaRect(cnt)
        #box = cv2.boxPoints(rect)
        #box = np.int0(box)
        #cv2.drawContours(image,[box],0,(0,0,255),2)
        
        #fit a line to the contour
        rows,cols = imageHSV.shape[:2]#this gets the parameters of the image
        logger.debug("rows = %s cols= %s", rows, cols)
        [vx,vy,x,y] = cv2.fitLine(cnt, cv2.DIST_L2,0,0.01,0.01).ravel()
        logger.debug("line parameters %s", [vx,vy,x,y])
        lefty = int((-x*vy/vx) + y)
        righty = int(((cols-x)*vy/vx)+y)
        logger.debug("righty=%s lefty=%s", righty, lefty)
        #Ang = arctan(opp/ajd)

        adj = cols
        opp = lefty - righty
        logger.debug("adj = %s, opp = %s", adj, opp)
        angle = math.atan(opp/adj)*(180/math.pi)
        if (angle < 0):
            angle = angle + 90
        else:
            angle = angle - 90
        logger.debug("angle = %s", -angle)
        distance = int(cols/2) - int(x)
        logger.debug("distance = %s", distance)
        if righty > 100000 or lefty > 100000:
            #clamp the values
            cv2.line(imageHSV,(int(cols/2),0),(int(cols/2),rows-1),(0,255,0),2)
        else:
            cv2.line(imageHSV,(cols-1,righty),(0,lefty),(0,255,0),2)
    else:
        angle = 1000
        distance = 1000
    
    cv2.imshow("Camera ORIG", image)
    cv2.imshow("Camera HSV", imageHSV)
    #cv2.imshow("Line", line)
    key = cv2.waitKey(10) #show the image for 10m
    result = [-angle,distance]
    logger.debug("line result = %s", result)
    return result


def takePicture(picam2):
    if picam2 is None:
        raise CameraUnavailableError('camera unavailable')
    return capture_line_follow_gray(picam2)
    
def findLineBW(image):
    # Tuned on a 640-wide frame: on a wider one (native capture) the erosion, the minimum area and the reported
    # distance scale with the width, so the result means the same thing at any capture size.
    px = image.shape[1] / 640.0
    imageNew = cv2.cvtColor(image, cv2.COLOR_GRAY2RGB)

    #line = cv2.inRange(image, (100,100,100), (180,255,255))
    line = cv2.inRange(image, 10,100)
    #line = cv2.Canny(image, 10,80)
    kernel = np.ones((3,3), np.uint8)
    line = cv2.erode(line, kernel, iterations=max(1, round(10 * px)))
    line = cv2.dilate(line, kernel, iterations=max(1, round(5 * px)))
    #line = ~line
    contours, hierarchy = cv2.findContours(line,cv2.RETR_TREE,cv2.CHAIN_APPROX_SIMPLE)
    
    
    
    if (len(contours) > 0):
        biggestContourSize = 0
        biggestContourIndex = 0
        biggestContourAngle = 0
        biggestRect = 0
        index = 0
        for cnt in contours:
            #cnt = contours[0]
            #cv2.drawContours(image, [cnt], 0, (0,255,0), 5)
            #find the minimum area rectangle
            rect = cv2.minAreaRect(cnt)
            cntSize = rect[1][0]*rect[1][1]
            if (cntSize > biggestContourSize):
                biggestContourSize = cntSize
                biggestContourIndex = index
                biggestContourAngle = rect[2]
                biggestRect = rect
            index = index + 1
            #box = cv2.boxPointscv2(rect)
            #box = np.int0(box)
            #cv2.drawContours(image,[box],0,(0,0,255),2)
    
        cnt = contours[biggestContourIndex]
        rect = cv2.minAreaRect(cnt)
        rectSize = rect[1][0]*rect[1][1]
        if (rectSize < 3000 * px * px):
            angle = 1000
            distance = 1000
        else:
            
            cv2.drawContours(imageNew, [cnt], 0, (0,255,0), 4)
            #fit a line to the contour
            rows,cols = imageNew.shape[:2]#this gets the parameters of the image
            [vx,vy,x,y] = cv2.fitLine(cnt, cv2.DIST_L2,0,0.01,0.01).ravel()
            lefty = int((-x*vy/vx) + y)
            righty = int(((cols-x)*vy/vx)+y)
            #Ang = arctan(opp/ajd)
            
            adj = cols
            opp = lefty - righty
            angle = math.atan(opp/adj)*(180/math.pi)
            if (angle < 0):
                angle = angle + 90
            else:
                angle = angle - 90
                
            #angle = biggestContourAngle
            distance = int((int(cols/2) - int(rect[0][0])) / px)
            cv2.line(imageNew,(cols-1,righty),(0,lefty),(0,255,0),2)
    else:
        angle = 1000
        distance = 1000
    
    #cv2.imshow("Camera ORIG", image)
    #cv2.imshow("Camera BW", image)
    #cv2.imshow("Line", line)
    #key = cv2.waitKey(10) #show the image for 10m
    result = [-angle,distance]
    return result, imageNew
    
    

    
    




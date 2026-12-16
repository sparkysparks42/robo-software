# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from dt_apriltags import Detector
import numpy
import os
import cv2
from config import APRILTAG_NTHREADS
from robot_logging import get_logger
#from picamera2 import Picamera2, Preview

logger = get_logger("vision/apriltag")


def Init():
    at_detector = Detector(families='tag36h11',
                       nthreads=APRILTAG_NTHREADS,
                       quad_decimate=1.0,
                       quad_sigma=0.0,
                       refine_edges=1,
                       decode_sharpening=0.25,
                       debug=0)
    return at_detector


def Find(at_detector, image):
    #grayImg = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)
    #tags = at_detector.detect(img, True, camera_params, parameters['sample_test']['tag_size'])
    if image is None:
        logger.warning("apriltag detect: no image")
        return []

    if len(getattr(image, "shape", ())) == 2:
        detect_image = image
    else:
        channels = int(image.shape[2]) if len(image.shape) >= 3 else 0
        if channels == 1:
            detect_image = image[:, :, 0]
        elif channels == 3:
            detect_image = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        elif channels == 4:
            detect_image = cv2.cvtColor(image, cv2.COLOR_BGRA2GRAY)
        else:
            raise ValueError(f"unsupported apriltag image shape: {getattr(image, 'shape', None)}")

    tags = at_detector.detect(detect_image)
    if len(tags) == 0:
        logger.debug("apriltag detect: found 0 tags")
        return tags

    logger.info("apriltag detect: found %s tags", len(tags))
    for idx, tag in enumerate(tags, start=1):
        fam = getattr(tag, 'tag_family', b'')
        if isinstance(fam, (bytes, bytearray)):
            fam = fam.decode(errors='ignore')
        center = getattr(tag, 'center', None)
        center_text = 'unknown'
        if center is not None and len(center) >= 2:
            center_text = f"({float(center[0]):.1f}, {float(center[1]):.1f})"
        margin = float(getattr(tag, 'decision_margin', 0.0))
        hamming = int(getattr(tag, 'hamming', -1))
        logger.info(
            "apriltag detect: tag[%s] id=%s family=%s center=%s margin=%.2f hamming=%s",
            idx,
            int(tag.tag_id),
            fam,
            center_text,
            margin,
            hamming,
        )
    return tags
    

def Overlay(tags, image):
    for tag in tags:
        for idx in range(len(tag.corners)):
            cv2.line(image, tuple(tag.corners[idx-1, :].astype(int)), tuple(tag.corners[idx, :].astype(int)), (0, 0, 255),4)

        cv2.putText(image, str(tag.tag_id),
                    org=(tag.corners[0, 0].astype(int)+10,tag.corners[0, 1].astype(int)+10),
                    fontFace=cv2.FONT_HERSHEY_SIMPLEX,
                    fontScale=0.8,
                    color=(0, 0, 255))
    return image
        
        
    #cv2.imshow('Detected tags', img)
    #k = cv2.waitKey(100)
    #if k == 27:         # wait for ESC key to exit
    #    cv2.destroyAllWindows()
    #    break

#! /usr/bin/python
# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT


# import the necessary packages
import sys
from pathlib import Path

from imutils import paths
import face_recognition
#import argparse
import pickle
import cv2
import os

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT))
from vision import edgetpu, facedetect  # noqa: E402
from vision.enrollment import ENROLLMENT_DIR, FACE_DATA_DIR  # noqa: E402

ENCODINGS_PATH = ENROLLMENT_DIR / 'encodings.pickle'
imagePaths = sorted(paths.list_images(str(FACE_DATA_DIR))) if FACE_DATA_DIR.is_dir() else []
if not imagePaths:
    raise SystemExit(f"No enrollment photos in {FACE_DATA_DIR}. Add photos under <person-name>/ first.")
ENROLLMENT_DIR.mkdir(parents=True, exist_ok=True)

# The Coral recognizer's enrollment (face_embeddings.pickle) needs the Coral itself, so stop
# robot.service first (only one process can hold it). Without it only encodings.pickle is rebuilt.
# It finds faces with the Coral face model, as at runtime: its boxes are not dlib HOG's, and the
# alignment depends on the box (facedetect.landmark_box).
if facedetect.init() == edgetpu.BACKEND_CORAL and facedetect._recognizer is None:
	facedetect.load_embedder()
coral = facedetect.backend() == edgetpu.BACKEND_CORAL and facedetect._recognizer is not None
if not coral:
	print("[WARN] Coral unavailable: {} is NOT rebuilt".format(facedetect.FACE_EMBEDDINGS_PATH))
coralNames = []
coralEmbeddings = []

# our images are located in the dataset folder
print("[INFO] start processing faces...")


# initialize the list of known encodings and known names
knownEncodings = []
knownNames = []

# loop over the image paths
for (i, imagePath) in enumerate(imagePaths):
	# extract the person name from the image path
	print("[INFO] processing image {}/{}".format(i + 1,
		len(imagePaths)))
	name = imagePath.split(os.path.sep)[-2]

	# load the input image and convert it from RGB (OpenCV ordering)
	# to dlib ordering (RGB)
	image = cv2.imread(imagePath)
	if image is None:
		print("[WARN] unreadable image: {}".format(imagePath))
		continue
	rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)

	# detect the (x, y)-coordinates of the bounding boxes
	# corresponding to each face in the input image
	boxes = face_recognition.face_locations(rgb,
		model="hog")

	print("boxes = ", boxes)
	# compute the facial embedding for the face
	encodings = face_recognition.face_encodings(rgb, boxes)

	# loop over the encodings
	for encoding in encodings:
		# add each encoding + name to our set of known names and
		# encodings
		knownEncodings.append(encoding)
		knownNames.append(name)

	# the Coral recognizer's embeddings, found and embedded exactly as vision/facedetect.py does
	if coral:
		for box in facedetect._coral_face_boxes(rgb):
			for embedding in facedetect.enrollment_embeddings(rgb, box):
				coralEmbeddings.append(embedding)
				coralNames.append(name)

# dump the facial encodings + names to disk
print("[INFO] serializing encodings...")
data = {"encodings": knownEncodings, "names": knownNames}
f = open(ENCODINGS_PATH, "wb")
f.write(pickle.dumps(data))
f.close()

if coral:
	with open(facedetect.FACE_EMBEDDINGS_PATH, "wb") as f:
		pickle.dump({"embeddings": coralEmbeddings, "names": coralNames}, f)
	print("[INFO] {} Coral embeddings -> {}".format(len(coralEmbeddings), facedetect.FACE_EMBEDDINGS_PATH))

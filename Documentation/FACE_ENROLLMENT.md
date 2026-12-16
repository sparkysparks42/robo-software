# Local face enrollment

Face detection works without enrollment. Faces receive the label `Unknown` until you enroll
people locally. Enrollment files and photos are private runtime data and are excluded from Git.
Only use pickle files you created or trust; pickle is executable serialization.

Enrollment lives in the repo's gitignored `local/enrollment/` folder (with the robot's other private
files, Documentation/SETUP.md step 9): `encodings.pickle`, `face_embeddings.pickle`, and the photos under
`local/enrollment/facedata/<person-label>/`. `ROBO_FACE_ENROLLMENT_DIR` and `ROBO_FACE_DATA_DIR` in
`local/robot.env` point them elsewhere.

```sh
mkdir -p ~/robot/src/robosrc/local/enrollment/facedata/<person-label>
```

Run `python tools/train_model.py` with the service stopped to generate CPU encodings and, when
available, Coral embeddings. Restart the service after enrollment. The training tool refuses an
empty photo directory before changing existing enrollment.
Missing, empty, unreadable, or malformed databases disable their recognition backend while face
detection continues. CPU enrollment can still recognize faces when Coral enrollment is unavailable.

Follow-face does not use enrollment: it locks onto the first face it sees and follows that face by
its Coral embedding (`FACE_LOCK_*` in `config.py`).

# Optional wake-word classifiers

The command catalog defines 23 custom classifier names, but public source exports do not include
their `.tflite` weights. Their original training inputs have not been confirmed. The documented
[training recipe](TRAINING.md) uses `davidscripka/openwakeword_features`, whose
[dataset metadata](https://huggingface.co/datasets/davidscripka/openwakeword_features/raw/main/README.md)
identifies CC BY-NC-SA 4.0. No claim is made that custom weights are cleared under MIT or that all
training outputs automatically inherit a particular dataset license.

The openWakeWord software library is Apache 2.0; its code license does not establish redistribution
rights for arbitrary classifier weights or training inputs.

To use classifiers you are licensed to use, place `<name>.tflite` files in a private directory and
set `ROBO_WAKEWORD_MODEL_DIR` in the `robot.service` environment. Without that variable the lookup
directory is this `owwmodels/` folder. OpenAI Realtime requires only `rowbow.tflite`; the OpenWakeWord
command interface requires the full `VOICE_WAKEWORD_MODELS` list in `voice_command_catalog.py`.
Restart the service after configuring the directory. Keep locally supplied weights out of commits.

If required classifiers are absent, startup logs a warning and disables the voice listener.
CLI/FIFO and web controls remain available. Private development checkouts and deployed robots
retain their existing classifier files; the export policy does not remove those copies.

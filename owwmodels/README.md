# Wake-word classifiers

The 23 custom openWakeWord classifiers named in `voice_command_catalog.py` are in this folder. They are
licensed under [CC BY-NC-SA 4.0](../LICENSES/CC-BY-NC-SA-4.0.txt), not the project's MIT license: you may
use, share and adapt them for non-commercial purposes, with attribution, and share adapted models under
the same license.

**Why CC BY-NC-SA 4.0.** Their negative training data includes the openWakeWord ACAV100M features
([openwakeword_features](https://huggingface.co/datasets/davidscripka/openwakeword_features), by David
Scripka), which are licensed CC BY-NC-SA 4.0. openWakeWord's own pre-trained models use the same license
for the same reason.

| Classifiers | Trained | Positive samples |
|---|---|---|
| `rowbow`, `stop`, `Scan`, `Go_To`, `Sleep`, `Follow_Line`, `Find_April_Tag` | 2024 | Recordings of mike costa's voice |
| `map`, `explore`, `list_commands`, `relocalize`, `escape`, `get_status`, `one`–`ten` | 2026, with the [training recipe](TRAINING.md) | Piper TTS (`en_US-libritts_r-medium`) |

The 2026 classifiers also used AudioSet, FMA and the MIT room impulse responses as background and
augmentation data. Each file's SHA-256 and training sources are in `LICENSES/model-manifest.json`.

**Attribution.** "Robo wake-word classifiers by mike costa, licensed CC BY-NC-SA 4.0; trained with
openWakeWord and its ACAV100M features by David Scripka."

For commercial use, train your own classifiers with inputs licensed for that use ([TRAINING.md](TRAINING.md)).

## Using other classifiers

To load classifiers from another folder, set `ROBO_WAKEWORD_MODEL_DIR` in the `robot.service` environment.
Without that variable the lookup directory is this `owwmodels/` folder. OpenAI Realtime requires only
`rowbow.tflite`; the OpenWakeWord command interface requires the full `VOICE_WAKEWORD_MODELS` list in
`voice_command_catalog.py`. Restart the service after configuring the directory.

If required classifiers are absent, startup logs a warning and disables the voice listener.
CLI/FIFO and web controls remain available.

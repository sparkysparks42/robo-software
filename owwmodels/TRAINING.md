# Training custom wake-word models

This trains new [openWakeWord](https://github.com/dscripka/openWakeWord) `.tflite` models for the
per-phrase voice commands in `owwmodels/` (see `voice_command_catalog.py` and
`audio_pipeline.py`). Training happens on a separate machine with more compute than the robot —
not on `robot1`/`robot2` — ideally one with an NVIDIA GPU, though CPU-only also works.

## Training input licenses

This is a technical recipe, not a clearance of the resulting weights for public redistribution.
The [openwakeword_features dataset](https://huggingface.co/datasets/davidscripka/openwakeword_features)
is labeled CC BY-NC-SA 4.0. AudioSet clips, FMA recordings, Piper voices, and the other inputs also
require their own review. Preserve the source, version, license and permitted uses of every input
in your training records. Use inputs with appropriate rights for your intended release; changing
the classifier's file format does not resolve input-license questions. The existing custom weights
are excluded from public exports until their provenance and redistribution terms are resolved.

## 1. Environment setup (training machine only)

Requires Python 3.10 and, for an NVIDIA GPU, a matching CUDA driver.

```bash
python3.10 -m venv venv
source venv/bin/activate

# PyTorch: pick the index URL matching your CUDA version (cu121 shown; CPU-only omit --index-url)
pip install torch --index-url https://download.pytorch.org/whl/cu121
pip install torchaudio==2.5.1 --index-url https://download.pytorch.org/whl/cu121  # match torch's own version exactly

git clone https://github.com/dscripka/openWakeWord
pip install -e ./openWakeWord

git clone https://github.com/rhasspy/piper-sample-generator
mkdir -p piper-sample-generator/models
wget -O piper-sample-generator/models/en_US-libritts_r-medium.pt \
  'https://github.com/rhasspy/piper-sample-generator/releases/download/v2.0.0/en_US-libritts_r-medium.pt'
pip install piper-tts==1.3.0

# webrtcvad-wheels is a prebuilt drop-in for webrtcvad -- avoids needing a C compiler toolchain
pip install webrtcvad-wheels numpy piper-phonemize "setuptools<81"

pip install mutagen==1.47.0 torchinfo==1.8.0 torchmetrics==1.2.0 speechbrain==0.5.14 \
  audiomentations==0.33.0 torch-audiomentations==0.11.0 acoustics==0.2.6 \
  pronouncing==0.2.0 datasets==2.14.6 deep-phonemizer==0.0.19

# tensorflow-cpu is only used for the final ONNX -> tflite export step, and pins numpy/protobuf/onnx
# down from whatever the packages above resolved to -- install it last, in this order:
pip install tensorflow-cpu==2.8.1 tensorflow_probability==0.16.0 onnx_tf==1.10.0
pip install "numpy==1.23.5" "protobuf==3.20.1" "onnx==1.12.0" "pyarrow<14"
```

`openWakeWord`'s shared feature-extraction models are not bundled with the pip package and are not
auto-downloaded; fetch them once into the cloned repo:

```bash
mkdir -p openWakeWord/openwakeword/resources/models
cd openWakeWord/openwakeword/resources/models
for f in embedding_model.onnx embedding_model.tflite melspectrogram.onnx melspectrogram.tflite; do
  wget "https://github.com/dscripka/openWakeWord/releases/download/v0.5.1/$f"
done
cd -
```

`piper-sample-generator`'s current release moved the sample-generation function into a package
(`piper_sample_generator.__main__.generate_samples`) instead of the flat `generate_samples.py`
module that `openWakeWord/openwakeword/train.py` imports (`from generate_samples import
generate_samples`), and it no longer resamples its output to 16kHz (it writes at the voice model's
native rate, 22050Hz for `en_US-libritts_r-medium`, but every downstream step requires 16kHz).
Add this shim at the root of the cloned `piper-sample-generator` repo to bridge both gaps:

```python
# piper-sample-generator/generate_samples.py
import glob, os
from pathlib import Path
import numpy as np
import scipy.io.wavfile
import scipy.signal
from piper_sample_generator.__main__ import generate_samples as _generate_samples

_DEFAULT_MODEL = str(Path(__file__).parent / "models" / "en_US-libritts_r-medium.pt")
_TARGET_SR = 16000

def _resample_dir_to_16k(output_dir):
    for path in glob.glob(os.path.join(str(output_dir), "*.wav")):
        sr, data = scipy.io.wavfile.read(path)
        if sr == _TARGET_SR:
            continue
        data = data.astype(np.float32) / 32768.0
        resampled = scipy.signal.resample(data, int(len(data) * _TARGET_SR / sr))
        scipy.io.wavfile.write(path, _TARGET_SR, (resampled * 32767).astype(np.int16))

def generate_samples(*args, **kwargs):
    kwargs.setdefault("model", _DEFAULT_MODEL)
    result = _generate_samples(*args, **kwargs)
    output_dir = kwargs.get("output_dir") or (args[1] if len(args) > 1 else None)
    if output_dir is not None:
        _resample_dir_to_16k(output_dir)
    return result
```

## 2. Shared training data (one-time downloads, reused by every model)

- **Room impulse responses** — MIT's dataset via HuggingFace (`datasets.load_dataset`,
  `"davidscripka/MIT_environmental_impulse_responses"`, streaming); save each clip as 16-bit PCM
  wav.
- **Background noise** — a sample of AudioSet plus the Free Music Archive. AudioSet
  (`agkphysics/AudioSet` on HuggingFace) is distributed as per-shard parquet files
  (`data/bal_train/<NN>.parquet`) with FLAC bytes embedded in an `audio` struct column; decode with
  `soundfile` and resample to 16kHz. FMA is available via `datasets.load_dataset("rudraml/fma",
  name="small", split="train", streaming=True)`.
- **Generic negative training features** — a large precomputed feature set for the classifier to
  learn to reject ordinary speech/noise:
  `https://huggingface.co/datasets/davidscripka/openwakeword_features/resolve/main/openwakeword_features_ACAV100M_2000_hrs_16bit.npy`
  (~17GB).
- **False-positive validation features** — a general-purpose mixed speech/noise/music set:
  `.../openwakeword_features/resolve/main/validation_set_features.npy` (~185MB). On a
  memory-constrained training machine, use a row-sliced subset of this file instead of the full
  set — `train.py` expands it into an O(rows) sliding-window array (~16x its on-disk size) that
  stays resident for the entire training run.

## 3. Training config

Each phrase gets its own YAML config; start from
`openWakeWord/examples/custom_model.yml`, which documents every field inline. Key settings:

```yaml
model_name: "map"
target_phrase: ["map"]
custom_negative_phrases: []   # phrases this model should explicitly learn to reject -- see section 5
n_samples: 20000              # positive training samples; also sets adversarial-negative count
n_samples_val: 2000
steps: 125000                 # must scale with n_samples -- see note below
piper_sample_generator_path: "./piper-sample-generator"
rir_paths: ["./mit_rirs"]
background_paths: ["./audioset_16k", "./fma"]
false_positive_validation_data_path: "./validation_set_features.npy"
feature_data_files:
  "ACAV100M_sample": "./openwakeword_features_ACAV100M_2000_hrs_16bit.npy"
batch_n_per_class: {"ACAV100M_sample": 1024, "adversarial_negative": 50, "positive": 50}
model_type: "dnn"
layer_size: 32
max_negative_weight: 1500
target_false_positives_per_hour: 0.2
```

**`n_samples` and `steps` must scale together.** `n_samples` sets both the positive sample count
*and* the number of generated adversarial-negative phrases (phonetic near-misses of the target),
so raising it alone makes the training task harder without giving the model more steps to converge
on it — this measurably produces a *worse* model, not a better one. 20000 samples / 125000 steps
is a validated combination; scale both together, not independently.

On a RAM-constrained machine (e.g. under 16GB), reduce `batch_n_per_class`'s `ACAV100M_sample`
value (e.g. to 256) and pass `num_workers=1, prefetch_factor=2` to the `DataLoader` construction in
`openWakeWord/openwakeword/train.py` (`num_workers = os.cpu_count()//2` by default) — the 17GB
negative-feature file is memory-mapped, and multiple parallel workers each paging through large
distinct regions of a file much bigger than RAM can exhaust it.

## 4. Running the pipeline

```bash
python openWakeWord/openwakeword/train.py --training_config map_model.yaml --generate_clips
python openWakeWord/openwakeword/train.py --training_config map_model.yaml --augment_clips
python openWakeWord/openwakeword/train.py --training_config map_model.yaml --train_model
```

Re-running `--generate_clips` after raising `n_samples` tops up existing clips rather than
regenerating them — except for `positive_test`/`negative_test`, which lack the explicit
`file_names=` argument the training/adversarial-negative generators use and so silently overwrite
existing files at the same names instead of growing the set; delete those two directories first if
increasing `n_samples_val`. Pass `--overwrite` to `--augment_clips` whenever the underlying clips
changed, to force feature recomputation.

Output lands in `<output_dir>/<model_name>.onnx` and `<output_dir>/<model_name>.tflite`. A
correctly-exported model is close to 206,748 bytes — a large deviation from that means the export
used a different architecture/pipeline than expected.

## 5. Evaluating and iterating

`--train_model` prints `Final Model Accuracy`/`Recall`/`False Positives per Hour` against the
validation set. These numbers are only a first signal — per-model false-accept rate in the actual
deployment room, and confusability against the *other* trained phrases (each model is an
independent binary classifier, never evaluated against sibling phrases during training), both need
live testing after deployment. If a phrase turns out to be confused with another one in live
testing, add the confusing phrase to the affected model's `custom_negative_phrases` and retrain
(only the negative clips need regenerating: delete `negative_train`/`negative_test` under that
model's `output_dir` and rerun the pipeline). If a model false-accepts on ambient noise/silence,
raise `max_negative_weight` and retrain (no clip regeneration needed for this one -- only
`--train_model` needs rerunning).

## 6. Deploying a trained model

1. Copy `<model_name>.tflite` into your private `ROBO_WAKEWORD_MODEL_DIR` (or local `owwmodels/`).
   Record its training provenance and license; do not add it to a public export without review.
2. Add the model name to `VOICE_WAKEWORD_MODELS` and its spoken phrase to `VOICE_COMMAND_SPEECH`
   in `voice_command_catalog.py`, keeping the two lists positionally aligned.
3. Add a detection block to `CheckForAudioCommand()` in `audio_pipeline.py`:
   ```python
   mdl = "map"
   if prediction[mdl] >= 0.50:
       print(mdl + " prediction = " + str(prediction[mdl]))
       result = OWW_COMMAND_MAP
       owwModel.reset()
   ```
   (`OWW_COMMAND_MAP` must already exist in `config.py` and have FIFO/dispatch handling
   elsewhere in the codebase; a model with no command implementation yet can be wired as a
   log-only check instead, printing the score without setting `result`.)
4. Restart `robot.service` and confirm `journalctl` shows the new name in `oww model keys` before
   testing the phrase live.

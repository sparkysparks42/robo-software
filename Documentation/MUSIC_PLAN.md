# Music Playback Plan

**Status: PLANNING. Nothing implemented yet. The next step is the echo-cancel measurement in §6,
which decides how voice commands work while music plays — implementation waits on it.**

Goal: the robot plays music through its own speaker, controlled by voice, `robo` CLI and the web
UI, without the music breaking voice commands or the robot's own speech.

---

## 1. Decisions already made

- **robot1 stays on Debian 12 Bookworm** (glibc 2.36). No Trixie upgrade for this feature.
- **No phone-as-remote.** Spotify (if added) must be controlled by the robot itself, not by
  picking robot1 as a speaker in the Spotify app.
- **Player: `mpv`** (`sudo apt install mpv`, Bookworm repo). Headless, plays local files and
  HTTP streams alike, and is controllable while running over a JSON IPC socket
  (`--input-ipc-server=<sock>`): pause, next, volume, stop, "what's playing". `ffplay` (installed)
  cannot be controlled once started; `cvlc` (installed) can, but is heavier and clunkier to script.
- **Two volume knobs:**
  - **Master** — the existing `robot_speech.set_volume()` / `get_volume()` (`wpctl` on
    `@DEFAULT_AUDIO_SINK@`), already wired to the voice volume command and the web UI. Moves
    speech and music together. Unchanged.
  - **Music level** — mpv's own `--volume` / IPC `set_property volume`, applied *inside* the
    master, so music can sit below speech. Same idea as `PIPER_PLAYBACK_VOLUME` for Piper. Exposed
    as `robo music volume <0-100>`; default from config.
- **Ducking during the robot's speech** is in scope (§4).
- **Voice commands while music plays must work** before the feature ships (§5).

## 2. Audio stack facts (robot1)

- PipeWire 0.3.65 + WirePlumber + `pipewire-pulse`. No PulseAudio daemon.
  `pactl info` → `PulseAudio (on PipeWire 0.3.65)`.
- Default sink: Jieli USB speaker (`alsa_output.usb-Jieli_Technology_UACDemoV1.0_…analog-stereo`).
- Default source: C-Media / PCM2902 USB mic, input only
  (`alsa_input.usb-C-Media_Electronics_Inc._USB_PnP_Sound_Device-00.analog-mono`).
- Routing has one source of truth: the PipeWire default sink (`wpctl set-default`), see
  `hardware/HARDWARE.md`. mpv plays to the default sink, so it needs no routing of its own.
- PipeWire allows several capture clients at once, so a test script can record the mic while
  `robot.service` is running.
- Installed and available: `libpipewire-module-echo-cancel.so`, `libspa-aec-webrtc.so`,
  `libwebrtc-audio-processing1` 0.3 (§5.2).

## 3. Music sources

| Source | How | Status |
|---|---|---|
| **Local MP3s** | Files copied onto the robot (scp) into a music folder; `mpv` plays them | First to build |
| **Media server on the Tailscale network** | Self-hosted server on the machine that holds the library; robot streams over Tailscale with `mpv <url>`. Navidrome (Subsonic API: search, albums, playlists, stream URLs) is the simplest fit; Jellyfin also works | Build after local MP3s; server choice open |
| **Internet radio** | `mpv <stream-url>`; the free radio-browser.info API finds stations by name/genre (SomaFM, NPR, BBC, …). No account, legal | Cheap add-on once mpv is in |
| **Spotify** | §3.1 | Deferred |
| YouTube / YouTube Music | `yt-dlp` + `mpv`, `ytmusicapi` search. Against YouTube's terms; breaks every few months | Not planned |
| Pandora | `pianobar` CLI (unofficial). Stations only | Not planned |
| Apple Music, Amazon Music | No Linux client or playback API | Not possible |
| Tidal, Qobuz | Playback is hardware-partner only; unofficial clients fragile | Not planned |
| Deezer, SoundCloud | APIs mostly closed to new apps | Not planned |

### 3.1 Spotify (deferred)

The Spotify Web API cannot play audio; it only controls a Spotify Connect player that is running
somewhere. Robot-controlled Spotify therefore needs two parts:

1. **A player on the robot.**
   - **Spotify Soloist** — Spotify's official headless Linux client. Plays via PipeWire (PulseAudio
     fallback), has a local WebSocket control API (play/pause/seek/volume/shuffle/repeat, queue).
     Setup needs a Premium account and a Soloist API key (developer dashboard → Soloist). Builds
     expire 90 days after build date (exit code 10), so it needs a scheduled re-download.
     **The arm64 build needs glibc 2.38 and does not run on Bookworm** (`GLIBC_2.38 not found`,
     tested on robot1). Viable only inside a Docker container (Debian Trixie image, host
     networking, PipeWire socket mounted). Docker is installed on robot1.
   - **go-librespot** — unofficial single Go binary, runs natively on Bookworm, local HTTP API that
     can play a Spotify URI directly. Reverse-engineered, so Spotify can break it; headless login
     reports are mixed. Fallback if Soloist-in-Docker is not worth it.
2. **A Spotify developer app (Web API)** so the robot can search and start playback on its own
   player: `robo music play <artist>` → search → `PUT /me/player/play` with the robot's
   `device_id`. One-time OAuth login; the robot keeps a refresh token.

Development Mode rules (current):

- Free to join; the app owner must keep Spotify Premium or the app stops working.
- 5 users per app.
- Search capped at 10 results per request (paginate with `offset`).
- Removed for Development Mode apps: artist top tracks, new releases, browse categories, batch
  lookups (`GET /tracks`, `/albums`, …), other users' profiles/playlists. Search, own playlists,
  library and player control remain.
- Extended quota (beyond these limits) is for registered businesses with large user counts — not
  applicable.

References: [Feb 2026 Dev Mode migration guide](https://developer.spotify.com/documentation/web-api/tutorials/february-2026-migration-guide),
[Start playback](https://developer.spotify.com/documentation/web-api/reference/start-a-users-playback),
[Soloist overview](https://developer.spotify.com/documentation/soloist/concepts/overview),
[Soloist getting started](https://developer.spotify.com/documentation/soloist/tutorials/getting-started),
[go-librespot](https://github.com/devgianlu/go-librespot).

## 4. Player design

- **One music controller** owns a single `mpv` process (started with `--no-video --idle
  --input-ipc-server=<sock> --volume=<music level>`), talks to it over the IPC socket, and is the
  only thing that starts/stops it. Sources (§3) just hand it a file list or URL.
- **Commands:** `robo music play [name | shuffle]`, `stop`, `pause`, `resume`, `next`,
  `volume <0-100>` (music level), `status`. Voice and web UI call the same controller.
- **Ducking during speech.** `robot_speech.SpeechGate` already marks "the robot is speaking"
  (`begin()` before speech, `end()` + `SPEECH_TAIL_SEC` after) and is shared across processes. The
  controller polls `gate.muted()` (~50 ms) and, while muted, ramps mpv's volume down to
  `MUSIC_DUCK_VOLUME`; when the gate opens it ramps back to the music level. Polling the gate keeps
  ducking working for every speech path (espeak, Piper, OpenAI TTS, Realtime) without touching
  each one. Same treatment while an OpenAI Realtime session is active (`VoiceSessionFlag`).
- **Wake-word duck** (§5.3) uses the same ramp.
- **STOP** (voice, web, CLI) stops music as well as any running behavior.
- Music is not a behavior: it does not block or get blocked by roaming. Open question whether the
  deploy "restart only when idle" check should also wait for music to finish (§7).

## 5. Voice commands while music plays

### 5.1 The problem

The USB mic hears the music.

1. **Voice is drowned out** — "robo" and "stop" score lower under music.
2. **Lyrics trigger commands** — `stop` fires at 0.20 with no wake word; the command models
   (scan, explore, go to, …) fire at 0.50. A sung "stop" only stops the song; a lyric scoring as
   "explore" would start the robot driving.

Speech-only ducking (§4) does not help: it ducks when the *robot* talks, not when the user does.

### 5.2 Layer 1 — acoustic echo cancellation (AEC)

**How it works.** The canceller gets two inputs: the **reference** (exactly what is sent to the
speaker) and the **mic**. An adaptive filter continuously learns how the reference turns into
"music as heard by the mic" — delay, room reflections, speaker coloring — predicts that echo and
subtracts it. A residual echo suppressor then turns down what is left. The result is a mic signal
that is mostly the person talking.

**WebRTC.** The canceller engine is Google's WebRTC audio processing module (the part of the
WebRTC real-time-communication project that does echo cancellation, noise suppression and gain
control in Chrome/Meet calls), packaged standalone as `libwebrtc-audio-processing`. It runs
entirely on the Pi — no network, no Google service. PipeWire's `module-echo-cancel` uses it as its
engine (the only other installed engine is `null`, a no-op).

**How it is wired.** `module-echo-cancel` creates a virtual sink and a virtual source. Everything
plays into the virtual sink (which forwards to the Jieli speaker and gives the canceller its
reference); everything records from the virtual source (the cleaned C-Media mic). Enabling it
means making those the default sink/source — it changes routing for **all** robot audio (speech,
Realtime, music), so it is enabled only after the §6 measurement.

**Separate USB devices.** Mic and speaker have separate clocks. That is the normal case for WebRTC
(webcam mic + laptop speakers in a Meet call): it estimates delay and compensates drift, and
PipeWire's adaptive resampling of the follower device removes long-term drift on top of that.
Separate clocks are not the main risk. What differs from a Meet call:

1. **Older canceller.** Bookworm's PipeWire uses `libwebrtc-audio-processing` 0.3, the generation
   before Google's AEC3 (1.x library). It works, but is weaker than what Chrome/Meet ships.
2. **Much worse echo-to-voice ratio.** Continuous full-band music from a speaker centimeters from
   the mic on the same chassis, user possibly meters away — versus far-end speech at moderate
   volume on a call. Double-talk (user speaking over the echo) is the normal case here, not the
   occasional one.
3. **The listener is a wake-word model, not a person.** Residual echo and suppressor artifacts a
   person ignores may cost openWakeWord (trained on clean speech) more score.

Also limiting regardless of clocks: speaker distortion at high volume and chassis rattle are not
linear copies of the reference and cannot be cancelled, and mic clipping defeats cancellation
entirely. Keeping the music level (§1) moderate matters.

Expectation: AEC should help substantially; §6 confirms and tunes it. Bonus if it works: the user
can also interrupt the robot's own speech (barge-in).

### 5.3 Layer 2 — restricted command set while music plays

Independent of AEC quality, while mpv is playing only `stop`, the wake word and the music commands
are accepted. Motion-starting commands are ignored, so lyrics cannot drive the robot.

### 5.4 Layer 3 — duck on wake word

When "robo" is detected, music ramps down to ~10% for the command window, then back. "robo … stop"
works even with weak cancellation.

### 5.5 Always available

Web UI stop button and `robo music stop`.

## 6. Next step: AEC measurement

A standalone test script on robot1 (runs alongside `robot.service`, no restart, no routing change):

1. Loads a temporary `module-echo-cancel` instance (WebRTC engine) with its own virtual sink and
   source — not set as default.
2. Plays music at normal listening level into the echo-cancel sink (an MP3 copied to the robot, or
   a SomaFM stream).
3. Records simultaneously from the **raw mic** and the **echo-cancelled source**.
4. The operator, at the robot, says "stop" and "robo" several times, at a few distances.
5. Runs the same openWakeWord models over both recordings and reports per-utterance scores for
   `stop` and `rowbow`, plus false-trigger scores on music-only stretches for every model.
6. Unloads the module.

Outcome decides: enable AEC robot-wide (§5.2) + layers 2–3, or ship layers 2–3 alone.

## 7. Open questions

- **"stop" during music:** keep plain "stop" (no wake word) as today — a false stop is harmless,
  a hard-to-trigger stop is worse — or require "robo stop" while music plays?
- **Media server:** Navidrome or Jellyfin on the Tailscale machine.
- **Deploy check:** should "restart only when idle" also wait while music plays, or is a restart
  stopping the music acceptable?
- **Spotify:** Soloist in Docker vs go-librespot, if Spotify is still wanted after local + server
  + radio.

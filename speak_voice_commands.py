# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

from time import sleep

from robot_speech import speak
from voice_command_catalog import VOICE_COMMAND_SPEECH


def getRecognizedCommandsSpeech():
    return list(VOICE_COMMAND_SPEECH)


def speakRecognizedCommands():
    speak("Recognized voice commands are")
    cmds = getRecognizedCommandsSpeech()
    for i, cmd in enumerate(cmds):
        if i > 0:
            sleep(1)
        speak(cmd)

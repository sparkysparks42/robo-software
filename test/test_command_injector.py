# SPDX-FileCopyrightText: 2026 mike costa <mike@mike-costa.com>
# SPDX-License-Identifier: MIT

import unittest

from config import (
    OWW_COMMAND_CAM_SET,
    OWW_COMMAND_COME_HERE,
    OWW_COMMAND_FOLLOW_ME,
    OWW_COMMAND_GOTO,
    OWW_COMMAND_JOG_CAM,
    OWW_COMMAND_JOG_DRIVE,
    OWW_COMMAND_LIST_COMMANDS,
    OWW_COMMAND_MANUAL_MAP,
    OWW_COMMAND_MAP_LOAD,
    OWW_COMMAND_MAP_SAVE,
    OWW_COMMAND_MARK_TAG,
    OWW_COMMAND_PRIMITIVE_ARC,
    OWW_COMMAND_PRIMITIVE_DRIVE,
    OWW_COMMAND_PRIMITIVE_SPIN,
    OWW_COMMAND_RELOCALIZE,
    OWW_COMMAND_ROBO,
    OWW_COMMAND_SCAN360,
)
from test_injector import _parse_fifo_command


class TestFifoCommandParsing(unittest.TestCase):
    def test_named_command_normalization(self):
        self.assertEqual(_parse_fifo_command("wakeup"), OWW_COMMAND_ROBO)
        self.assertEqual(_parse_fifo_command("list commands"), OWW_COMMAND_LIST_COMMANDS)
        self.assertEqual(_parse_fifo_command("LIST-COMMANDS"), OWW_COMMAND_LIST_COMMANDS)
        self.assertEqual(_parse_fifo_command("follow-me"), OWW_COMMAND_FOLLOW_ME)
        self.assertEqual(_parse_fifo_command("COME_HERE"), OWW_COMMAND_COME_HERE)

    def test_motion_commands_accept_optional_speed(self):
        self.assertEqual(_parse_fifo_command("spin 90"), (OWW_COMMAND_PRIMITIVE_SPIN, (90.0, None)))
        self.assertEqual(_parse_fifo_command("drive:-12.5 0.7"), (OWW_COMMAND_PRIMITIVE_DRIVE, (-12.5, 0.7)))

    def test_motion_commands_require_distance_or_degrees(self):
        self.assertIsNone(_parse_fifo_command("spin"))
        self.assertIsNone(_parse_fifo_command("drive"))


class TestManualMapCommandParsing(unittest.TestCase):
    def test_manual_map_and_scan360_tokens(self):
        self.assertEqual(_parse_fifo_command("MANUAL_MAP"), OWW_COMMAND_MANUAL_MAP)
        self.assertEqual(_parse_fifo_command("manual-map"), OWW_COMMAND_MANUAL_MAP)
        self.assertEqual(_parse_fifo_command("SCAN360"), OWW_COMMAND_SCAN360)
        self.assertEqual(_parse_fifo_command("scan360"), OWW_COMMAND_SCAN360)


class TestJogCommandParsing(unittest.TestCase):
    def test_drive_jog_directions(self):
        for direction in ("fwd", "rev", "cw", "ccw", "stop"):
            self.assertEqual(
                _parse_fifo_command("JOG %s" % direction.upper()),
                (OWW_COMMAND_JOG_DRIVE, (direction,)),
            )

    def test_camera_jog_directions(self):
        for direction in ("up", "down", "left", "right", "center", "stop"):
            self.assertEqual(
                _parse_fifo_command("CAM %s" % direction.upper()),
                (OWW_COMMAND_JOG_CAM, (direction,)),
            )

    def test_separator_and_case_normalization(self):
        expected = (OWW_COMMAND_JOG_DRIVE, ("fwd",))
        for text in ("JOG FWD", "jog fwd", "JOG-FWD", "jog:fwd", "  Jog   Fwd  "):
            self.assertEqual(_parse_fifo_command(text), expected, text)
        self.assertEqual(_parse_fifo_command("CAM-CENTER"), (OWW_COMMAND_JOG_CAM, ("center",)))

    def test_unknown_directions_are_refused(self):
        for text in ("jog sideways", "jog", "cam", "cam tilt", "jog up", "cam fwd", "jog 5"):
            self.assertIsNone(_parse_fifo_command(text), text)

    def test_existing_commands_still_parse(self):
        """The jog regexes run before the motion ones and must not shadow them."""
        self.assertEqual(_parse_fifo_command("spin 90"), (OWW_COMMAND_PRIMITIVE_SPIN, (90.0, None)))
        self.assertEqual(_parse_fifo_command("drive -12.5"), (OWW_COMMAND_PRIMITIVE_DRIVE, (-12.5, None)))
        self.assertEqual(_parse_fifo_command("arc 5 0.5"), (OWW_COMMAND_PRIMITIVE_ARC, (5.0, 0.5, None)))
        self.assertEqual(_parse_fifo_command("wakeup"), OWW_COMMAND_ROBO)
        self.assertEqual(_parse_fifo_command("LIST-COMMANDS"), OWW_COMMAND_LIST_COMMANDS)


class TestMarkTagCommandParsing(unittest.TestCase):
    def test_bare_token_resolves_currently_visible_tag(self):
        self.assertEqual(_parse_fifo_command("MARK_TAG"), OWW_COMMAND_MARK_TAG)
        self.assertEqual(_parse_fifo_command("mark-tag"), OWW_COMMAND_MARK_TAG)

    def test_explicit_tag_id(self):
        self.assertEqual(_parse_fifo_command("MARK_TAG 5"), (OWW_COMMAND_MARK_TAG, (5,)))
        self.assertEqual(_parse_fifo_command("mark_tag:12"), (OWW_COMMAND_MARK_TAG, (12,)))

    def test_malformed_argument_is_unparseable(self):
        self.assertIsNone(_parse_fifo_command("MARK_TAG abc"))


class TestCamSetCommandParsing(unittest.TestCase):
    def test_exact_pan_tilt(self):
        self.assertEqual(_parse_fifo_command("CAM SET 135 124"), (OWW_COMMAND_CAM_SET, (135.0, 124.0)))
        self.assertEqual(_parse_fifo_command("cam-set:90 100"), (OWW_COMMAND_CAM_SET, (90.0, 100.0)))

    def test_negative_and_decimal_angles(self):
        self.assertEqual(_parse_fifo_command("CAM SET -12.5 78.25"), (OWW_COMMAND_CAM_SET, (-12.5, 78.25)))

    def test_missing_argument_is_unparseable(self):
        self.assertIsNone(_parse_fifo_command("CAM SET 135"))
        self.assertIsNone(_parse_fifo_command("CAM SET"))

    def test_does_not_shadow_or_get_shadowed_by_plain_cam_jog(self):
        self.assertEqual(_parse_fifo_command("CAM left"), (OWW_COMMAND_JOG_CAM, ("left",)))
        self.assertEqual(_parse_fifo_command("CAM SET 135 124"), (OWW_COMMAND_CAM_SET, (135.0, 124.0)))


class TestGotoCommandParsing(unittest.TestCase):
    def test_bare_token_has_no_destination(self):
        # Unlike MARK_TAG, GOTO has no "whatever's currently visible" fallback -- a bare token
        # still parses (falls through to COMMAND_NAME_MAP) but carries no tag id argument.
        self.assertEqual(_parse_fifo_command("GOTO"), OWW_COMMAND_GOTO)
        self.assertEqual(_parse_fifo_command("goto"), OWW_COMMAND_GOTO)

    def test_explicit_tag_id(self):
        self.assertEqual(_parse_fifo_command("GOTO 3"), (OWW_COMMAND_GOTO, (3,)))
        self.assertEqual(_parse_fifo_command("goto:12"), (OWW_COMMAND_GOTO, (12,)))

    def test_malformed_argument_is_unparseable(self):
        self.assertIsNone(_parse_fifo_command("GOTO abc"))


class TestRelocalizeCommandParsing(unittest.TestCase):
    """`robo relocalize --no-move` / `--pan-sweep` (2026-09-16): two diagnostic movement tiers --
    see behaviors/relocalize.py::run_relocalize's no_move/pan_sweep docstrings."""

    def test_bare_token_has_no_flag(self):
        self.assertEqual(_parse_fifo_command("RELOCALIZE"), OWW_COMMAND_RELOCALIZE)
        self.assertEqual(_parse_fifo_command("relocalize"), OWW_COMMAND_RELOCALIZE)

    def test_no_move_variants(self):
        expected = (OWW_COMMAND_RELOCALIZE, ("no_move",))
        for text in (
            "RELOCALIZE --no-move", "relocalize --no-move", "RELOCALIZE NO_MOVE",
            "relocalize:no-move", "RELOCALIZE NOMOVE", "  relocalize   no-move  ",
        ):
            self.assertEqual(_parse_fifo_command(text), expected, text)

    def test_pan_sweep_variants(self):
        expected = (OWW_COMMAND_RELOCALIZE, ("pan_sweep",))
        for text in (
            "RELOCALIZE --pan-sweep", "relocalize --pan-sweep", "RELOCALIZE PAN_SWEEP",
            "relocalize:pan-sweep", "RELOCALIZE PANSWEEP", "  relocalize   pan-sweep  ",
        ):
            self.assertEqual(_parse_fifo_command(text), expected, text)

    def test_malformed_flag_is_unparseable(self):
        self.assertIsNone(_parse_fifo_command("RELOCALIZE --nomove-please"))
        self.assertIsNone(_parse_fifo_command("RELOCALIZE --pansweep-please"))
        self.assertIsNone(_parse_fifo_command("RELOCALIZE somewhere"))


class TestMapSaveLoadCommandParsing(unittest.TestCase):
    """`robo map --save <name>` / `robo map --load <name>` (2026-09-16): named map snapshots so
    the robot can resume a previously-mapped space without re-mapping it. Unlike MARK_TAG, the
    name is MANDATORY -- there is no sensible default, so a bare MAP_SAVE/MAP_LOAD is unparseable
    rather than falling through to a COMMAND_NAME_MAP entry (neither has one)."""

    def test_explicit_name(self):
        self.assertEqual(_parse_fifo_command("MAP_SAVE kitchen"), (OWW_COMMAND_MAP_SAVE, ("kitchen",)))
        self.assertEqual(_parse_fifo_command("map_save:kitchen"), (OWW_COMMAND_MAP_SAVE, ("kitchen",)))
        self.assertEqual(_parse_fifo_command("MAP_LOAD kitchen"), (OWW_COMMAND_MAP_LOAD, ("kitchen",)))
        self.assertEqual(_parse_fifo_command("map_load:kitchen"), (OWW_COMMAND_MAP_LOAD, ("kitchen",)))

    def test_name_charset(self):
        self.assertEqual(
            _parse_fifo_command("MAP_SAVE living-room_2"), (OWW_COMMAND_MAP_SAVE, ("living-room_2",))
        )

    def test_bare_token_is_unparseable(self):
        self.assertIsNone(_parse_fifo_command("MAP_SAVE"))
        self.assertIsNone(_parse_fifo_command("MAP_LOAD"))

    def test_name_with_illegal_characters_is_unparseable(self):
        self.assertIsNone(_parse_fifo_command("MAP_SAVE ../etc"))
        self.assertIsNone(_parse_fifo_command("MAP_SAVE some room"))
        self.assertIsNone(_parse_fifo_command("MAP_SAVE -leading-hyphen"))


if __name__ == "__main__":
    unittest.main(verbosity=2)

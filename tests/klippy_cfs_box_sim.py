# AFCProject Automated Filament Changer
#
# Copyright (C) 2026 AFCProject
#
# This file may be distributed under the terms of the GNU GPLv3 license.

# A Creality CFS box simulated on a pty, for klippy integration tests. Loaded by a
# [cfs_box_sim] section, it answers the RS-485 protocol the way a box with firmware v113
# behaves on hardware: idle, print and error modes, latched errors (0x16 retract into an
# empty slot, 0x50 runout, 0x52 stuck spool), and the extrude/retract stages. Stage 5
# polls feed the filament, which reaches the toolhead sensor after feed_polls of them, and
# a finished retract clears it again. The frames AFC sends and the time stage 6 follows
# the toolhead sensor show in get_status for ASSERT.
import os
import struct
import tty

FRAME_HEAD = 0xF7
MODE_NUMBERS = {"idle": 0, "reload": 3, "print": 2, "error": 4}
UID = bytes(range(0x10, 0x1C))


def crc8(data):
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def encode(addr, status, function_code, data=b""):
    body = bytes([3 + len(data), status, function_code]) + bytes(data)
    return bytes([FRAME_HEAD, addr]) + body + bytes([crc8(body)])


class CFSBoxSim:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        self.path = config.get("path")
        self.addr = config.getint("box_addr", 1)
        self.material = config.getint("slots", 0)
        self.connected = 0
        self.mode = config.get("initial_mode", "idle")
        self.error_code = config.getint("initial_error", 0)
        self.print_slot = config.getint("initial_print_slot", 0)
        self.feed_polls = config.getint("feed_polls", 3)
        self.stage5_polls = 0
        self.frames = []
        self.sensor_time = None
        self.stage6_after_sensor_ms = -1.0
        self.buf = b""

        self.master, slave = os.openpty()
        tty.setraw(slave)
        self.slave = slave
        os.set_blocking(self.master, False)
        if os.path.lexists(self.path):
            os.unlink(self.path)
        os.symlink(os.ttyname(slave), self.path)
        self.printer.register_event_handler("klippy:ready", self._ready)
        self.gcode.register_command("CFS_SIM", self.cmd_CFS_SIM)

    def _ready(self):
        self.reactor.register_fd(self.master, self._readable)

    # Wire

    def _readable(self, eventtime):
        try:
            self.buf += os.read(self.master, 4096)
        except BlockingIOError:
            return
        while True:
            start = self.buf.find(bytes([FRAME_HEAD]))
            if start < 0:
                self.buf = b""
                return
            self.buf = self.buf[start:]
            if len(self.buf) < 3:
                return
            total = 3 + self.buf[2]
            if len(self.buf) < total:
                return
            frame, self.buf = self.buf[:total], self.buf[total:]
            if crc8(frame[2:-1]) != frame[-1]:
                continue
            addr, function_code, data = frame[1], frame[4], bytes(frame[5:-1])
            if addr not in (self.addr, 0xFE, 0xFF):
                continue
            self.frames.append(f"{function_code:02x}:{data.hex()}")
            reply = self._answer(function_code, data, eventtime)
            if reply is not None:
                reply_status, reply_data = reply
                os.write(self.master, encode(self.addr, reply_status, function_code, reply_data))

    def _latch(self, code):
        self.mode = "error"
        self.error_code = code
        return code, b""

    def _answer(self, function_code, data, eventtime):
        if function_code == 0xA1:
            return None                      # already addressed: stays silent on discovery
        if function_code == 0xA2:
            return 0, b"\x00\x00" + UID
        if function_code == 0x14:
            return 0, b"113"
        if function_code == 0x04:
            mask, mode = data[0], data[1]
            if mode == 1:
                self.mode, self.error_code, self.print_slot = "idle", 0, 0
            else:
                self.mode, self.print_slot = "print", mask
            return 0, b""
        if function_code == 0x0A:
            status = 0
            if self.mode == "error":
                status = self.error_code
            elif (self.mode == "print"
                  and not self.material & self.print_slot):
                status = 0x50
            return status, bytes([27, 43, 0, MODE_NUMBERS[self.mode]])
        if function_code == 0x08:
            return 0, bytes([self.material if data[0] == 0 else self.connected])
        if function_code == 0x05:
            return 0, b"\x00"
        if function_code == 0x0E:
            return 0, struct.pack(">f", -515.0)
        if function_code == 0x10:
            return self._extrude(data[0], data[1], eventtime)
        if function_code == 0x11:
            return self._retrude(data[0], data[1])
        return 0, b""

    def _extrude(self, mask, stage, eventtime):
        if stage == 0:
            if not self.material & mask:
                return self._latch(0x08)
            self.mode, self.connected, self.stage5_polls = "reload", mask, 0
            return 0, bytes([MODE_NUMBERS["reload"]])
        if stage == 5:
            self.stage5_polls += 1
            if self.stage5_polls == self.feed_polls:
                self.reactor.register_callback(
                    lambda event_time: self.set_toolhead(event_time, True))
            return 0, struct.pack(">f", -515.0 - 300.0 * self.stage5_polls)
        if stage == 6:
            if self.sensor_time is not None:
                self.stage6_after_sensor_ms = round((eventtime - self.sensor_time) * 1000, 1)
            return 0, b""
        if stage == 7:
            self.mode = "idle"
        return 0, b""

    def _retrude(self, mask, stage):
        if not self.material & mask:
            return self._latch(0x16)
        if stage == 1:
            self.connected &= ~mask
            self.reactor.register_callback(
                lambda event_time: self.set_toolhead(event_time, False))
        return 0, b""

    # Toolhead sensor, set the way a switch edge sets it

    def set_toolhead(self, eventtime, present, runout=False):
        extruder = self.printer.lookup_object("AFC_extruder extruder")
        extruder.tool_start_callback(eventtime, present)
        sensor = extruder.fila_tool_start
        if sensor is not None:
            sensor.runout_helper.filament_present = present
        if present:
            self.sensor_time = self.reactor.monotonic()
        elif runout:
            extruder.handle_start_runout(eventtime)

    # Test control

    def cmd_CFS_SIM(self, gcmd):
        if gcmd.get("SLOTS", None) is not None:
            self.material = gcmd.get_int("SLOTS")
        if gcmd.get("CONNECTED", None) is not None:
            self.connected = gcmd.get_int("CONNECTED")
        if gcmd.get_int("ENWIND", 0):
            self._latch(0x52)
        if gcmd.get("ERROR", None) is not None:
            self._latch(gcmd.get_int("ERROR"))
        if gcmd.get_int("CLEAR_FRAMES", 0):
            self.frames = []
        toolhead = gcmd.get_int("TOOLHEAD", None)
        if toolhead is not None:
            runout = bool(gcmd.get_int("RUNOUT", 0))
            self.reactor.register_callback(
                lambda event_time: self.set_toolhead(event_time, bool(toolhead), runout))

    def get_status(self, eventtime=None):
        return {
            "mode": self.mode,
            "error_code": self.error_code,
            "print_slot": self.print_slot,
            "material": self.material,
            "connected": self.connected,
            "frames": list(self.frames),
            "stage6_after_sensor_ms": self.stage6_after_sensor_ms,
        }


def load_config(config):
    return CFSBoxSim(config)

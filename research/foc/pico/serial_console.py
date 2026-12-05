#!/usr/bin/env python3
"""RP2040 motor console for macOS/Linux; uses only the Python standard library."""

import argparse
import codecs
from collections import deque
import curses
import math
import os
import select
import sys
import termios
import time


class SerialPort:
    def __init__(self, path, baud):
        speed = getattr(termios, "B" + str(baud), None)
        if speed is None:
            raise ValueError("Unsupported baud rate: " + str(baud))
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        self.original = None
        try:
            self.original = termios.tcgetattr(self.fd)
            settings = termios.tcgetattr(self.fd)
            settings[0] = 0
            settings[1] = 0
            settings[2] = termios.CLOCAL | termios.CREAD | termios.CS8
            settings[3] = 0
            settings[4] = settings[5] = speed
            settings[6][termios.VMIN] = 0
            settings[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, settings)
        except BaseException:
            self.close()
            raise
        self.decoder = codecs.getincrementaldecoder("utf-8")(errors="replace")

    def receive(self, timeout=0):
        if not select.select([self.fd], [], [], timeout)[0]:
            return ""
        try:
            data = os.read(self.fd, 65536)
        except BlockingIOError:
            return ""
        if not data:
            raise OSError("Serial device disconnected")
        text = self.decoder.decode(data)
        # Do not interpret terminal escape/control sequences sent by the device.
        return "".join(c for c in text if c.isprintable() or c in "\n\t")

    def send(self, command):
        pending = memoryview((command + "\n").encode("utf-8"))
        deadline = time.monotonic() + 2
        while pending:
            remaining = deadline - time.monotonic()
            if remaining <= 0 or not select.select([], [self.fd], [], remaining)[1]:
                raise OSError("Serial write timed out")
            try:
                written = os.write(self.fd, pending)
            except BlockingIOError:
                continue
            if written == 0:
                raise OSError("Serial device disconnected during write")
            pending = pending[written:]

    def close(self):
        try:
            if self.original is not None:
                termios.tcsetattr(self.fd, termios.TCSANOW, self.original)
        except (OSError, termios.error):
            pass
        finally:
            os.close(self.fd)


def console(window, port, label):
    curses.noecho()
    curses.cbreak()
    window.keypad(True)
    window.timeout(50)
    lines = deque(maxlen=2000)
    partial = ""
    command = ""
    cursor = 0
    history = []
    history_index = 0
    draft = ""

    def draw(y, text, width, style=0):
        try:
            window.addnstr(y, 0, text, max(0, width - 1), style)
        except curses.error:
            pass

    while True:
        text = port.receive()
        if text:
            parts = (partial + text.expandtabs(4)).split("\n")
            lines.extend(parts[:-1])
            partial = parts[-1][-8192:]
        height, width = window.getmaxyx()
        window.erase()
        if height < 6 or width < 30:
            draw(0, "Please enlarge the terminal.", width)
        else:
            draw(0, label + " | Ctrl-C / Ctrl-D / :quit = exit", width, curses.A_REVERSE)
            draw(1, "T: velocity(rad/s) | o: offset | z: electric angle(rad)", width)
            visible = []
            for line in list(lines) + ([partial] if partial else []):
                visible.extend(
                    line[i:i + width - 1] for i in range(0, max(1, len(line)), width - 1)
                )
            for y, line in enumerate(visible[-(height - 4):], 2):
                draw(y, line, width)
            draw(height - 2, "Enter: send + LF | Up/Down: history | Ctrl-U: clear", width, curses.A_REVERSE)
            available = width - 4
            start = max(0, cursor - available)
            draw(height - 1, "> " + command[start:start + available + 1], width)
            window.move(height - 1, 2 + cursor - start)
        window.refresh()
        try:
            key = window.get_wch()
        except curses.error:
            continue
        if key in ("\x03", "\x04"):
            return
        if key in ("\n", "\r", curses.KEY_ENTER):
            if command.strip() == ":quit":
                return
            if command:
                port.send(command)
                lines.append("[TX] " + command)
                history.append(command)
                history = history[-100:]
            history_index = len(history)
            command = draft = ""
            cursor = 0
        elif key in (curses.KEY_BACKSPACE, "\x7f", "\b"):
            if cursor:
                command = command[:cursor - 1] + command[cursor:]
                cursor -= 1
        elif key == curses.KEY_DC:
            command = command[:cursor] + command[cursor + 1:]
        elif key == curses.KEY_LEFT:
            cursor = max(0, cursor - 1)
        elif key == curses.KEY_RIGHT:
            cursor = min(len(command), cursor + 1)
        elif key in (curses.KEY_HOME, "\x01"):
            cursor = 0
        elif key in (curses.KEY_END, "\x05"):
            cursor = len(command)
        elif key == "\x15":
            command = ""
            cursor = 0
        elif key == curses.KEY_UP and history_index > 0:
            if history_index == len(history):
                draft = command
            history_index -= 1
            command = history[history_index]
            cursor = len(command)
        elif key == curses.KEY_DOWN and history_index < len(history):
            history_index += 1
            command = history[history_index] if history_index < len(history) else draft
            cursor = len(command)
        elif isinstance(key, str) and key.isascii() and key.isprintable():
            command = command[:cursor] + key + command[cursor:]
            cursor += 1


def main():
    parser = argparse.ArgumentParser(
        description=__doc__,
        epilog="Commands: T queries velocity; T-15 sets rad/s; o230 sets offset; "
               "z1.0 sets electric angle. Enter sends LF. Exiting does not stop the motor.",
    )
    parser.add_argument("-p", "--port", default="/dev/tty.usbmodem1301")
    parser.add_argument("-b", "--baud", type=int, default=115200)
    parser.add_argument("--monitor", action="store_true", help="Read-only plain output")
    parser.add_argument("--seconds", type=float, help="Stop monitor after this many seconds")
    args = parser.parse_args()
    if args.seconds is not None and (
        not args.monitor or not math.isfinite(args.seconds) or args.seconds <= 0
    ):
        parser.error("--seconds requires --monitor and a positive finite value")
    if not args.monitor and (not sys.stdin.isatty() or not sys.stdout.isatty()):
        parser.error("Interactive mode requires a terminal; use --monitor for plain output")
    try:
        port = SerialPort(args.port, args.baud)
        try:
            label = "{} @ {} 8N1".format(args.port, args.baud)
            if args.monitor:
                print("Connected: " + label, file=sys.stderr)
                deadline = time.monotonic() + args.seconds if args.seconds else math.inf
                while time.monotonic() < deadline:
                    text = port.receive(min(0.1, max(0, deadline - time.monotonic())))
                    if text:
                        print(text, end="", flush=True)
            else:
                curses.wrapper(console, port, label)
        finally:
            port.close()
    except KeyboardInterrupt:
        pass
    except (OSError, termios.error, ValueError, curses.error) as error:
        print("Serial console: " + str(error), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())

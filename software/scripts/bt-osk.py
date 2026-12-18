#!/usr/bin/env python3
"""Compact D-Pad Virtual Keyboard for Raspberry Pi TTY (60x14 safe for 512x288)."""
import curses
import os
import sys


ROWS_LOWER = [
    ["1", "2", "3", "4", "5", "6", "7", "8", "9", "0", "DEL", "CLR"],
    ["q", "w", "e", "r", "t", "y", "u", "i", "o", "p", "-", "_"],
    ["a", "s", "d", "f", "g", "h", "j", "k", "l", "!", "@", "#"],
    ["z", "x", "c", "v", "b", "n", "m", ".", "*", "SHIFT"],
    ["0000", "1234", "SPACE", "CANCEL", "DONE"],
]

ROWS_UPPER = [
    ["1", "2", "3", "4", "5", "6", "7", "8", "9", "0", "DEL", "CLR"],
    ["Q", "W", "E", "R", "T", "Y", "U", "I", "O", "P", "+", "="],
    ["A", "S", "D", "F", "G", "H", "J", "K", "L", "/", ":", "?"],
    ["Z", "X", "C", "V", "B", "N", "M", ",", "&", "shift"],
    ["0000", "1234", "SPACE", "CANCEL", "DONE"],
]


def run_osk(stdscr, prompt_title):
    curses.curs_set(0)
    curses.noecho()
    curses.cbreak()
    stdscr.keypad(True)
    if curses.has_colors():
        curses.start_color()
        curses.use_default_colors()
        curses.init_pair(1, curses.COLOR_BLACK, curses.COLOR_CYAN)
        curses.init_pair(2, curses.COLOR_YELLOW, -1)
        curses.init_pair(3, curses.COLOR_BLACK, curses.COLOR_GREEN)
        curses.init_pair(4, curses.COLOR_WHITE, curses.COLOR_RED)

    pin = ""
    shift = False
    r = 0
    c = 0

    while True:
        rows = ROWS_UPPER if shift else ROWS_LOWER
        if r >= len(rows):
            r = len(rows) - 1
        if c >= len(rows[r]):
            c = len(rows[r]) - 1

        stdscr.erase()
        max_y, max_x = stdscr.getmaxyx()
        box_w = min(58, max_x - 2)
        x0 = max(0, (max_x - box_w) // 2)
        y0 = max(0, (max_y - 13) // 2)

        def put(y, x, s, attr=0):
            if 0 <= y < max_y and x < max_x:
                try:
                    stdscr.addstr(y, max(0, x), s[: max_x - max(0, x) - 1], attr)
                except curses.error:
                    pass

        put(y0, x0, "+" + "-" * (box_w - 2) + "+")
        title = f" {prompt_title} "
        put(y0 + 1, x0, "|" + title.center(box_w - 2) + "|", curses.A_BOLD | (curses.color_pair(2) if curses.has_colors() else 0))
        shown = (pin if len(pin) <= box_w - 14 else "..." + pin[-(box_w - 17):]) + "_"
        field = f" PIN: [ {shown:<{box_w - 12}} ] "
        put(y0 + 2, x0, "|" + field[: box_w - 2].ljust(box_w - 2) + "|", curses.A_BOLD)
        put(y0 + 3, x0, "+" + "-" * (box_w - 2) + "+")

        for ri, row in enumerate(rows):
            ry = y0 + 4 + ri
            cx = x0 + 2
            put(ry, x0, "|")
            put(ry, x0 + box_w - 1, "|")
            for ci, label in enumerate(row):
                txt = f" {label} " if len(label) > 1 else f"[{label}]"
                if ri == r and ci == c:
                    if label == "DONE":
                        attr = (curses.color_pair(3) if curses.has_colors() else curses.A_REVERSE) | curses.A_BOLD
                    elif label == "CANCEL":
                        attr = (curses.color_pair(4) if curses.has_colors() else curses.A_REVERSE) | curses.A_BOLD
                    else:
                        attr = (curses.color_pair(1) if curses.has_colors() else curses.A_REVERSE) | curses.A_BOLD
                else:
                    attr = curses.A_BOLD if label in ("DONE", "CANCEL", "0000", "1234", "DEL", "CLR") else 0
                put(ry, cx, txt, attr)
                cx += len(txt) + 1

        put(y0 + 9, x0, "+" + "-" * (box_w - 2) + "+")
        help_line = " D-Pad:Move  [A/Enter]:Press  [B/Bksp]:Del  [Y]:Case "
        put(y0 + 10, x0, "|" + help_line[: box_w - 2].center(box_w - 2) + "|")
        put(y0 + 11, x0, "+" + "-" * (box_w - 2) + "+")
        stdscr.refresh()

        ch = stdscr.getch()
        if ch == curses.KEY_UP:
            r = (r - 1) % len(rows)
            c = min(c, len(rows[r]) - 1)
        elif ch == curses.KEY_DOWN:
            r = (r + 1) % len(rows)
            c = min(c, len(rows[r]) - 1)
        elif ch == curses.KEY_LEFT:
            c = (c - 1) % len(rows[r])
        elif ch == curses.KEY_RIGHT:
            c = (c + 1) % len(rows[r])
        elif ch in (curses.KEY_BACKSPACE, 127, 8, ord("x"), ord("X")):
            pin = pin[:-1]
        elif ch in (ord("s"), ord("S")):
            shift = not shift
        elif ch == 27:  # Esc
            return None
        elif ch in (10, 13, curses.KEY_ENTER, ord(" "), ord("z"), ord("Z")):
            key = rows[r][c]
            if key == "DONE":
                return pin
            if key == "CANCEL":
                return None
            if key == "DEL":
                pin = pin[:-1]
            elif key == "CLR":
                pin = ""
            elif key == "SPACE":
                pin += " "
            elif key in ("SHIFT", "shift"):
                shift = not shift
            elif key in ("0000", "1234"):
                return key
            else:
                pin += key


def main():
    out_file = sys.argv[1] if len(sys.argv) > 1 else None
    title = sys.argv[2] if len(sys.argv) > 2 else "BLUETOOTH PASSWORD / PIN REQUIRED"
    tty_fd = os.open("/dev/tty", os.O_RDWR)
    os.dup2(tty_fd, 0)
    os.dup2(tty_fd, 1)
    result = curses.wrapper(run_osk, title)
    if result is None:
        sys.exit(1)
    if out_file:
        with open(out_file, "w", encoding="utf-8") as f:
            f.write(result)
    sys.exit(0)


if __name__ == "__main__":
    main()

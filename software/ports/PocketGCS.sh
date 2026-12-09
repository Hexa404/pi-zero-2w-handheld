#!/bin/bash
export SDL_VIDEODRIVER=fbcon
export SDL_FBDEV=/dev/fb0
export SDL_NOMOUSE=1
exec sudo -E /usr/bin/python3 /opt/pocketgcs/pocket_gcs.py
